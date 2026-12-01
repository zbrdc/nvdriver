//! Parsers for the GA102 GSP-RM boot-from-HS firmware containers of 580.178.04: the
//! SEC2 booter (`booter_load`/`booter_unload`: `nvfw_bin_hdr` + `nvfw_hs_header_v2`
//! + `nvfw_hs_load_header_v2`) and the RISC-V bootloader (`bootloader`: `nvfw_bin_hdr`
//! + `RM_RISCV_UCODE_DESC580`).
//!
//! The containers are the flat files NVIDIA builds from its bindata for nouveau
//! (`nouveau/extract-firmware-nouveau.py`, `booter()` and `bootloader()`, tag
//! 580.178.04). Every field read below is one the first on-silicon GA102 GSP boot
//! consumed (nvdriver PR #25 `ga102_gsp.c`: `booter_build()`, `bootloader_load()`,
//! MIT). Zero-allocation, `no_std`, bounds-checked; the views borrow the firmware blob.
//!
//! Layout of a booter (little-endian `u32` throughout):
//!
//! ```text
//! +0x00 nvfw_bin_hdr        magic 0x10de, version, size, hdr_offset, data_offset, data_size
//! +hdr  nvfw_hs_header_v2   sig_offset, sig_size, patch_loc_off, patch_idx_off,
//!                           patch_meta_off, meta_type, num_sig_off, load_hdr_off, 36
//! +sig  signatures          num_sigs x sig_size bytes (patched at `patch_loc` in DMEM)
//!        patch_loc, patch_idx, { fuse_ver, engine_id, ucode_id }, num_sigs
//! +lh   nvfw_hs_load_header_v2  os_code_off, os_code_size, os_data_off, os_data_size,
//!                           num_apps, app[0]{code_off, code_size, ...}
//! +data image               the Falcon code+data bytes
//! ```

/// `nvfw_bin_hdr::bin_magic`.
const BIN_MAGIC: u32 = 0x10de;
/// `nvfw_bin_hdr` bytes before the `nvfw_hs_header_v2` (`hdr_offset`).
const BIN_HDR_BYTES: usize = 24;
/// `nvfw_hs_header_v2` bytes read below (`sig_offset` .. `load_hdr_off`).
const HS_HDR_READ_BYTES: usize = 32;
/// `nvfw_hs_load_header_v2::header_size` of a 580.178.04 booter.
const HS_LOAD_HEADER_BYTES: usize = 36;
/// `sizeof(RM_RISCV_UCODE_DESC580)`: 21 `u32`.
const RISCV_UCODE_DESC_BYTES: usize = 84;
/// Smallest blob `booter_build()` accepts.
const MIN_BOOTER_BYTES: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    TooShort,
    BadMagic,
    BadHeaderOffset,
    BadPatchTable,
    NoSignatures,
    BadSignatureSize,
    BadSignatureBounds,
    BadImageBounds,
    BadPatchLoc,
}

fn u32_at(bytes: &[u8], off: usize) -> Result<u32, Error> {
    let end = off.checked_add(4).ok_or(Error::BadPatchTable)?;
    let b = bytes.get(off..end).ok_or(Error::BadPatchTable)?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn end_of(off: usize, size: usize, len: usize, err: Error) -> Result<usize, Error> {
    let end = off.checked_add(size).ok_or(err)?;
    if end > len {
        return Err(err);
    }
    Ok(end)
}

/// Reads the `nvfw_bin_hdr` common to both containers: `(hdr_offset, data_offset, data_size)`.
fn bin_hdr(bytes: &[u8], min_len: usize) -> Result<(usize, usize, usize), Error> {
    if bytes.len() < min_len {
        return Err(Error::TooShort);
    }
    if u32_at(bytes, 0).map_err(|_| Error::TooShort)? != BIN_MAGIC {
        return Err(Error::BadMagic);
    }
    let hdr = u32_at(bytes, 12)? as usize;
    let data_off = u32_at(bytes, 16)? as usize;
    let data_size = u32_at(bytes, 20)? as usize;
    end_of(data_off, data_size, bytes.len(), Error::BadImageBounds)?;
    Ok((hdr, data_off, data_size))
}

/// One HS falcon load: code+data bytes with their production signatures and the
/// placement the SEC2 boot programs (`struct ga102_hsfw` / `hsfw_boot()` of PR #25).
/// [`HsFalconImage::parse_booter`] builds one from a booter container, and
/// [`crate::gpu::gsp_fwsec::Vbios::fwsec`] from the FWSEC ucode of a VBIOS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HsFalconImage<'a> {
    /// Code+data bytes, placed at `imem_base_img` (IMEM) and `dmem_base_img` (DMEM).
    pub image: &'a [u8],
    /// `sig_count` production signatures, [`HS_SIGNATURE_BYTES`] each.
    pub signatures: &'a [u8],
    pub sig_count: u32,
    /// Offset of the signature inside the image's DMEM (`patch_loc`, or the FWSEC PKC).
    pub sig_base_img: u32,
    /// Instruction memory offset within `image` (`app_code_offset`).
    pub imem_base_img: u32,
    /// Falcon IMEM address the code lands at (`imem_pb`; 0 for a booter).
    pub imem_base: u32,
    pub imem_size: u32,
    /// Data memory offset within `image` (`os_data_offset`).
    pub dmem_base_img: u32,
    /// Falcon DMEM address the data lands at (`dmem_pb`; 0 for a booter).
    pub dmem_base: u32,
    /// DMEM bytes to load. May exceed the bytes after `dmem_base_img` in `image` (the
    /// FWSEC's DMEM is padded to 256 bytes); the loader zero-fills the rest.
    pub dmem_size: u32,
    /// Falcon boot address.
    pub boot_addr: u32,
    /// Fuse version the signatures are for (booter: `patch_meta.fuse_ver`, 1 = production;
    /// FWSEC: the `fuse_ver` mask `gsp_fwsec::select_signature_offset` walks).
    pub fuse_ver: u32,
    /// Falcon engine the image runs on (`patch_meta.engine_id`, 0x1 = SEC2).
    pub engine_id: u32,
    /// Ucode identifier (`patch_meta.ucode_id`, 3 = GSP booter).
    pub ucode_id: u32,
}

/// `HS_SIG_SIZE`: bytes of one HS signature (`96 * 4` in `hsfw_boot()` of PR #25).
pub const HS_SIGNATURE_BYTES: usize = 384;

impl<'a> HsFalconImage<'a> {
    /// Validates a SEC2 booter (`booter_load.bin` / `booter_unload.bin`): headers, patch
    /// table and bounds, and borrows its image and signatures.
    pub fn parse_booter(bytes: &'a [u8]) -> Result<Self, Error> {
        let (hs, data_off, data_size) = bin_hdr(bytes, MIN_BOOTER_BYTES)?;
        end_of(hs, HS_HDR_READ_BYTES, bytes.len(), Error::BadHeaderOffset)?;
        let sig_off = u32_at(bytes, hs)? as usize;
        let sig_size = u32_at(bytes, hs + 4)? as usize;
        let load_hdr_off = u32_at(bytes, hs + 28)? as usize;
        let patch = PatchTable::read(bytes, hs)?;
        let sig_count = patch.num_sigs;
        if sig_count == 0 {
            return Err(Error::NoSignatures);
        }
        if sig_size == 0 || !sig_size.is_multiple_of(sig_count as usize) {
            return Err(Error::BadSignatureSize);
        }
        let sig_start = sig_off
            .checked_add(patch.sig_idx as usize)
            .filter(|&start| start <= bytes.len())
            .ok_or(Error::BadSignatureBounds)?;
        let sig_end = end_of(sig_start, sig_size, bytes.len(), Error::BadSignatureBounds)?;
        let signatures = &bytes[sig_start..sig_end];
        end_of(
            load_hdr_off,
            HS_LOAD_HEADER_BYTES,
            bytes.len(),
            Error::BadHeaderOffset,
        )?;
        let dmem_base_img = u32_at(bytes, load_hdr_off + 8)?;
        let sig_base_img = patch.patch_loc;
        if sig_base_img < dmem_base_img {
            return Err(Error::BadPatchLoc);
        }
        Ok(Self {
            image: &bytes[data_off..data_off + data_size],
            signatures,
            sig_count,
            sig_base_img,
            imem_base_img: u32_at(bytes, load_hdr_off + 20)?,
            imem_base: 0,
            imem_size: u32_at(bytes, load_hdr_off + 24)?,
            dmem_base_img,
            dmem_base: 0,
            dmem_size: u32_at(bytes, load_hdr_off + 12)?,
            boot_addr: u32_at(bytes, load_hdr_off + 20)?,
            fuse_ver: patch.fuse_ver,
            engine_id: patch.engine_id,
            ucode_id: patch.ucode_id,
        })
    }

    /// Bytes per signature (`sig_size / num_sigs`, 384 on 580.178.04 GA102).
    pub const fn sig_size(&self) -> usize {
        self.signatures.len() / self.sig_count as usize
    }
    /// `sig_base_img - dmem_base_img`: where the signature lands in the Falcon's DMEM.
    pub const fn dmem_sign(&self) -> u32 {
        self.sig_base_img - self.dmem_base_img
    }
}

#[derive(Clone, Copy)]
struct PatchTable {
    patch_loc: u32,
    sig_idx: u32,
    num_sigs: u32,
    fuse_ver: u32,
    engine_id: u32,
    ucode_id: u32,
}

impl PatchTable {
    fn read(bytes: &[u8], hs: usize) -> Result<Self, Error> {
        let loc_off = u32_at(bytes, hs + 8)? as usize;
        let idx_off = u32_at(bytes, hs + 12)? as usize;
        let meta_off = u32_at(bytes, hs + 16)? as usize;
        end_of(meta_off, 12, bytes.len(), Error::BadPatchTable)?;
        Ok(Self {
            patch_loc: u32_at(bytes, loc_off)?,
            sig_idx: u32_at(bytes, idx_off)?,
            num_sigs: u32_at(bytes, u32_at(bytes, hs + 24)? as usize)?,
            fuse_ver: u32_at(bytes, meta_off)?,
            engine_id: u32_at(bytes, meta_off + 4)?,
            ucode_id: u32_at(bytes, meta_off + 8)?,
        })
    }
}

/// Bounds-checked view of the RISC-V bootloader (`bootloader.bin`).
#[derive(Clone, Copy, Debug)]
pub struct RiscvBootloader<'a> {
    image: &'a [u8],
    monitor_code_offset: u32,
    monitor_data_offset: u32,
    manifest_offset: u32,
    app_version: u32,
}

impl<'a> RiscvBootloader<'a> {
    /// Validates the `nvfw_bin_hdr` and that the descriptor and image are in bounds.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        let (hs, data_off, data_size) = bin_hdr(bytes, BIN_HDR_BYTES)?;
        end_of(
            hs,
            RISCV_UCODE_DESC_BYTES,
            bytes.len(),
            Error::BadHeaderOffset,
        )?;
        Ok(Self {
            image: &bytes[data_off..data_off + data_size],
            monitor_code_offset: u32_at(bytes, hs + 48)?,
            monitor_data_offset: u32_at(bytes, hs + 40)?,
            manifest_offset: u32_at(bytes, hs + 32)?,
            app_version: u32_at(bytes, hs + 28)?,
        })
    }

    /// The RISC-V code+data bytes.
    pub const fn image(&self) -> &'a [u8] {
        self.image
    }
    /// `RM_RISCV_UCODE_DESC580::monitorCodeOffset`.
    pub const fn monitor_code_offset(&self) -> u32 {
        self.monitor_code_offset
    }
    /// `RM_RISCV_UCODE_DESC580::monitorDataOffset`.
    pub const fn monitor_data_offset(&self) -> u32 {
        self.monitor_data_offset
    }
    /// `RM_RISCV_UCODE_DESC580::manifestOffset`.
    pub const fn manifest_offset(&self) -> u32 {
        self.manifest_offset
    }
    /// `RM_RISCV_UCODE_DESC580::appVersion`.
    pub const fn app_version(&self) -> u32 {
        self.app_version
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::env;
    use std::format;
    use std::fs;
    use std::vec;
    use std::vec::Vec;

    const SIG_SIZE: usize = 384;

    fn push_u32(buf: &mut Vec<u8>, v: u32) {
        buf.extend_from_slice(&v.to_le_bytes());
    }

    /// Builds a booter in the byte order `extract-firmware-nouveau.py::booter()` writes.
    fn build_booter(sigs: &[u8], image_len: usize, patch_loc: u32, num_sigs: u32) -> Vec<u8> {
        let mut buf = Vec::new();
        push_u32(&mut buf, BIN_MAGIC);
        push_u32(&mut buf, 1);
        push_u32(&mut buf, 0); // bin_size (256-byte rounded; unused by the readers)
        push_u32(&mut buf, 24); // hdr_offset
        let firmware_offset = 120 + sigs.len();
        push_u32(&mut buf, firmware_offset as u32);
        push_u32(&mut buf, image_len as u32);
        // nvfw_hs_header_v2 at +24
        push_u32(&mut buf, 60); // sig_offset
        push_u32(&mut buf, sigs.len() as u32);
        push_u32(&mut buf, (60 + sigs.len()) as u32); // patch_loc_off
        push_u32(&mut buf, (64 + sigs.len()) as u32); // patch_idx_off
        push_u32(&mut buf, (68 + sigs.len()) as u32); // patch_meta_off
        push_u32(&mut buf, 12); // meta_type
        push_u32(&mut buf, (80 + sigs.len()) as u32); // num_sig_off
        push_u32(&mut buf, (84 + sigs.len()) as u32); // load_hdr_off
        push_u32(&mut buf, 36); // load_hdr_size
        buf.extend_from_slice(sigs);
        push_u32(&mut buf, patch_loc);
        push_u32(&mut buf, 0); // patch_idx
        push_u32(&mut buf, 1); // fuse_ver
        push_u32(&mut buf, 0x1); // engine_id
        push_u32(&mut buf, 3); // ucode_id
        push_u32(&mut buf, num_sigs);
        // nvfw_hs_load_header_v2: os_code_off, os_code_size, os_data_off, os_data_size, num_apps,
        // app[0]{code_off, code_size, data_off, data_size}
        for v in [0x100u32, 0x200, 0x300, 0x100, 1, 0x100, 0x200, 0x300, 0x100] {
            push_u32(&mut buf, v);
        }
        buf.resize(buf.len() + image_len, 0xa5);
        buf
    }

    fn load_booter(bytes: &[u8]) -> Result<HsFalconImage<'_>, Error> {
        HsFalconImage::parse_booter(bytes)
    }

    #[test]
    fn booter_fields_match_the_flat_layout() {
        let sigs = vec![0x5au8; 2 * SIG_SIZE];
        let buf = build_booter(&sigs, 0x400, 0x310, 2);
        let b = load_booter(&buf).unwrap();
        assert_eq!(b.image.len(), 0x400);
        assert!(b.image.iter().all(|&x| x == 0xa5));
        assert_eq!(b.signatures, &sigs[..]);
        assert_eq!(b.sig_count, 2);
        assert_eq!(b.sig_size(), SIG_SIZE);
        assert_eq!(b.sig_base_img, 0x310);
        assert_eq!(b.dmem_sign(), 0x10);
        assert_eq!(b.imem_base_img, 0x100);
        assert_eq!(b.imem_size, 0x200);
        assert_eq!(b.dmem_base_img, 0x300);
        assert_eq!(b.dmem_size, 0x100);
        assert_eq!(b.boot_addr, 0x100);
        assert_eq!((b.fuse_ver, b.engine_id, b.ucode_id), (1, 0x1, 3));
    }

    #[test]
    fn booter_rejects_broken_containers() {
        let sigs = vec![0x5au8; 2 * SIG_SIZE];
        let good = build_booter(&sigs, 0x100, 0x310, 2);
        let mut bad = good.clone();
        bad[0..4].copy_from_slice(&0u32.to_le_bytes());
        assert_eq!(load_booter(&bad).unwrap_err(), Error::BadMagic);
        assert_eq!(load_booter(&good[..63]).unwrap_err(), Error::TooShort);
        let mut bad = good.clone();
        bad[28..32].copy_from_slice(&769u32.to_le_bytes()); // sig_size not a multiple of num_sigs
        assert_eq!(load_booter(&bad).unwrap_err(), Error::BadSignatureSize);
        let mut bad = good.clone();
        bad[28..32].copy_from_slice(&0u32.to_le_bytes()); // sig_size = 0
        assert_eq!(load_booter(&bad).unwrap_err(), Error::BadSignatureSize);
        let mut bad = good.clone();
        bad[80 + 2 * SIG_SIZE..84 + 2 * SIG_SIZE].copy_from_slice(&0u32.to_le_bytes()); // num_sigs
        assert_eq!(load_booter(&bad).unwrap_err(), Error::NoSignatures);
        let mut bad = good.clone();
        bad[20..24].copy_from_slice(&0xffffu32.to_le_bytes()); // data_size past the end
        assert_eq!(load_booter(&bad).unwrap_err(), Error::BadImageBounds);
        let mut bad = good.clone();
        bad[60 + 2 * SIG_SIZE..64 + 2 * SIG_SIZE].copy_from_slice(&0x2ffu32.to_le_bytes()); // patch_loc
        assert_eq!(load_booter(&bad).unwrap_err(), Error::BadPatchLoc);
        let mut bad = good.clone();
        bad[64 + 2 * SIG_SIZE..68 + 2 * SIG_SIZE].copy_from_slice(&(SIG_SIZE as u32).to_le_bytes()); // idx
        assert_eq!(load_booter(&bad).unwrap_err(), Error::BadSignatureBounds);
    }

    #[test]
    fn bootloader_fields_match_the_flat_layout() {
        let mut buf = Vec::new();
        for v in [BIN_MAGIC, 1, 24832, 24, 108, 24576] {
            push_u32(&mut buf, v);
        }
        // RM_RISCV_UCODE_DESC580: 21 u32, each set to its own index + 1 except the four read.
        for i in 0..21 {
            push_u32(&mut buf, i as u32 + 1);
        }
        for (field, value) in [(7, 0x26070403u32), (8, 0x1000), (10, 0x2000), (12, 0x1800)] {
            let at = 24 + 4 * field;
            buf[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }
        buf.resize(108 + 24576, 0x5a);
        let bl = RiscvBootloader::parse(&buf).unwrap();
        assert_eq!(bl.image().len(), 24576);
        assert_eq!(bl.app_version(), 0x26070403);
        assert_eq!(bl.manifest_offset(), 0x1000);
        assert_eq!(bl.monitor_data_offset(), 0x2000);
        assert_eq!(bl.monitor_code_offset(), 0x1800);
        let mut bad = buf.clone();
        bad[12..16].copy_from_slice(&0xffffu32.to_le_bytes()); // hdr_offset past the end
        assert_eq!(
            RiscvBootloader::parse(&bad).unwrap_err(),
            Error::BadHeaderOffset
        );
        let mut bad = buf.clone();
        bad[20..24].copy_from_slice(&0xffffu32.to_le_bytes()); // data_size past the end
        assert_eq!(
            RiscvBootloader::parse(&bad).unwrap_err(),
            Error::BadImageBounds
        );
        assert_eq!(
            RiscvBootloader::parse(&buf[..23]).unwrap_err(),
            Error::TooShort
        );
    }

    /// Fields of the real 580.178.04 GA102 containers, pinned so the parser cannot drift from
    /// the blobs the on-silicon boot consumed. For example
    /// `NV_RS_GA102_BOOTER_DIR=/lib/firmware/nvidia-rs/580.178.04/ga102`. Skipped when unset.
    #[test]
    fn real_ga102_containers() {
        let Ok(dir) = env::var("NV_RS_GA102_BOOTER_DIR") else {
            return;
        };
        let load = fs::read(format!("{dir}/booter_load.bin")).unwrap();
        let unload = fs::read(format!("{dir}/booter_unload.bin")).unwrap();
        let boot = fs::read(format!("{dir}/bootloader.bin")).unwrap();

        let b = HsFalconImage::parse_booter(&load).unwrap();
        assert_eq!((load.len(), b.image.len()), (61304, 60416));
        assert_eq!((b.sig_count, b.sig_size()), (2, 384));
        assert_eq!((b.sig_base_img, b.dmem_sign()), (0x8a10, 0x10));
        assert_eq!((b.fuse_ver, b.engine_id, b.ucode_id), (1, 0x1, 3));
        assert_eq!((b.imem_base_img, b.imem_size), (0x100, 0x8900));
        assert_eq!((b.dmem_base_img, b.dmem_size), (0x8a00, 0x6200));

        let u = HsFalconImage::parse_booter(&unload).unwrap();
        assert_eq!((unload.len(), u.image.len()), (41080, 40192));
        assert_eq!((u.sig_count, u.sig_size()), (2, 384));
        assert_eq!((u.sig_base_img, u.dmem_sign()), (0x5010, 0x10));
        assert_eq!((u.imem_base_img, u.imem_size), (0x100, 0x4f00));
        assert_eq!((u.dmem_base_img, u.dmem_size), (0x5000, 0x4d00));

        let r = RiscvBootloader::parse(&boot).unwrap();
        assert_eq!((boot.len(), r.image().len()), (24684, 24576));
        assert_eq!(
            (
                r.monitor_code_offset(),
                r.monitor_data_offset(),
                r.manifest_offset(),
                r.app_version()
            ),
            (0x1800, 0x800, 0x0, 0x0)
        );
    }
}
