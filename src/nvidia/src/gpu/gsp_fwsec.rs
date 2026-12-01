//! FWSEC command preparation for GSP boot (FRTS / SB), matching 580.178.04.
//!
//! Sources: `kgspPrepareForFwsecFrts_TU102`, `s_prepareForFwsec_TU102`,
//! `s_vbiosPatchInterfaceData` and `kgspExecuteFwsec_TU102` in
//! `kernel_gsp_frts_tu102.c` (NVIDIA open-gpu-kernel-modules, tag 580.178.04, MIT).
//!
//! The FWSEC ucode itself comes from the GPU VBIOS, which this tree does not carry:
//! [`Vbios`] walks a BAR0 PROM shadow to it (after `vbios_load()` and `fwsec_build()` of
//! nvdriver PR #25, MIT). The rest is the pieces that can be checked offline: the
//! command encoding, the DMEM interface patch, the signature-selection loop, and the
//! post-run FRTS/WPR2 result check. Booting FWSEC on SEC2 is not wired up yet.

use crate::gpu::gsp_boot_images::{HsFalconImage, HS_SIGNATURE_BYTES};
use crate::gpu::registers::RegisterIo;
use nv_rs_abi::NvStatus;

/// `FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3_CMD_FRTS`.
pub const FWSEC_CMD_FRTS: u32 = 0x15;
/// `FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3_CMD_SB`.
pub const FWSEC_CMD_SB: u32 = 0x19;
/// `FALCON_APPLICATION_INTERFACE_ENTRY_ID_DMEMMAPPER`.
pub const INTERFACE_ENTRY_ID_DMEMMAPPER: u32 = 0x4;
/// `FWSECLIC_FRTS_REGION_MEDIA_FB`.
pub const FRTS_REGION_MEDIA_FB: u32 = 2;
/// `NV_PGC6_AON_FRTS_INPUT_WPR_SIZE_..._WPR_SIZE_1MB_IN_4K`, i.e. 1 MiB of FRTS data.
pub const FRTS_REGION_SIZE_1MB_IN_4K: u32 = 0x100;
/// `FWSECLIC_READ_VBIOS_STRUCT_FLAGS`.
pub const READ_VBIOS_STRUCT_FLAGS: u32 = 2;

/// `NV_ERR_INVALID_OFFSET`. `nv_rs_abi` only names a few statuses; the rest are spelled
/// here the way `kernel_gsp_frts_tu102.c` returns them.
const INVALID_OFFSET: NvStatus = NvStatus(0x1c);
/// `NV_ERR_INVALID_DATA`.
const INVALID_DATA: NvStatus = NvStatus(0x25);
/// `NV_ERR_GENERIC`, the status `kgspExecuteFwsec_TU102` returns for every failed FRTS check.
const GENERIC: NvStatus = NvStatus(0xffff);

/// `offsetof(FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3, init_cmd)`.
///
/// The falcon application-interface header is not shipped with the open modules, so the
/// layout is taken from what `s_vbiosPatchInterfaceData` reads and writes: `cmdInBufferOffset`
/// at 8, `cmdInBufferSize` at 12, `initCmd` at 44, `sizeof` 64.
pub const DMEM_MAPPER_INIT_CMD_OFFSET: u32 = 44;
/// `sizeof(FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3)`.
pub const DMEM_MAPPER_SIZE: u32 = 64;

/// `NV_PBUS_VBIOS_SCRATCH(0x0E)`, which carries the FRTS error code in bits 31:16.
///
/// The names and addresses are taken from the one place this tree already derives them
/// (`gsp_boot::riscv_reg`, from `_nv041253rm`) instead of being restated here.
/// `published/turing/tu102/dev_fb.h` puts the WPR2 address at
/// `NV_PFB_PRI_MMU_WPR2_ADDR_LO/HI` = 0x001FA824 / 0x001FA828; `0x00100CD0` is
/// `NV_PFB_PRI_MMU_WPR_INFO_INDEX`, not the WPR2 address.
use crate::gpu::gsp_boot::riscv_reg::{
    NV_PBUS_VBIOS_SCRATCH_FRTS_ERR, NV_PFB_PRI_MMU_WPR2_ADDR_HI, NV_PFB_PRI_MMU_WPR2_ADDR_LO,
};

/// `FWSECLIC_READ_VBIOS_DESC` (24 bytes): `version`, `size`, `gfwImageOffset`,
/// `gfwImageSize`, `flags`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReadVbiosDesc {
    pub version: u32,
    pub size: u32,
    pub gfw_image_offset: u64,
    pub gfw_image_size: u32,
    pub flags: u32,
}

impl ReadVbiosDesc {
    pub const SIZE: u32 = 24;

    /// The descriptor `s_prepareForFwsec_TU102` builds for every FWSEC command.
    pub const fn display() -> Self {
        Self {
            version: 1,
            size: Self::SIZE,
            gfw_image_offset: 0,
            gfw_image_size: 0,
            flags: READ_VBIOS_STRUCT_FLAGS,
        }
    }

    pub fn write(&self, out: &mut [u8]) -> Option<()> {
        if out.len() < Self::SIZE as usize {
            return None;
        }
        out[0..4].copy_from_slice(&self.version.to_le_bytes());
        out[4..8].copy_from_slice(&self.size.to_le_bytes());
        out[8..16].copy_from_slice(&self.gfw_image_offset.to_le_bytes());
        out[16..20].copy_from_slice(&self.gfw_image_size.to_le_bytes());
        out[20..24].copy_from_slice(&self.flags.to_le_bytes());
        Some(())
    }
}

/// `FWSECLIC_FRTS_REGION_DESC` (20 bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrtsRegionDesc {
    pub version: u32,
    pub size: u32,
    /// `frtsOffset >> 12`.
    pub frts_region_offset_4k: u32,
    /// `NV_PGC6_AON_FRTS_INPUT_WPR_SIZE_...` (0x100 = 1 MiB).
    pub frts_region_size: u32,
    pub frts_region_media_type: u32,
}

impl FrtsRegionDesc {
    pub const SIZE: u32 = 20;

    pub const fn new(frts_offset: u64) -> Self {
        Self {
            version: 1,
            size: Self::SIZE,
            frts_region_offset_4k: (frts_offset >> 12) as u32,
            frts_region_size: FRTS_REGION_SIZE_1MB_IN_4K,
            frts_region_media_type: FRTS_REGION_MEDIA_FB,
        }
    }

    pub fn write(&self, out: &mut [u8]) -> Option<()> {
        if out.len() < Self::SIZE as usize {
            return None;
        }
        for (i, v) in [
            self.version,
            self.size,
            self.frts_region_offset_4k,
            self.frts_region_size,
            self.frts_region_media_type,
        ]
        .iter()
        .enumerate()
        {
            out[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
        }
        Some(())
    }
}

/// `FWSECLIC_FRTS_CMD`: the VBIOS descriptor followed by the FRTS region. Its fields are
/// 44 bytes, and `sizeof` rounds that to 48 (see [`FrtsCmd::SIZE`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrtsCmd {
    pub read_vbios: ReadVbiosDesc,
    pub frts_region: FrtsRegionDesc,
}

impl FrtsCmd {
    /// `sizeof(FWSECLIC_FRTS_CMD)` on 64-bit: 24 + 20 bytes of fields, rounded up to the
    /// struct's 8-byte alignment (`NvU64 gfwImageOffset`) for 48. `s_prepareForFwsec_TU102`
    /// passes `sizeof(frtsCmd)` as `cmdBufferSize`, so the tail padding is copied to DMEM.
    pub const SIZE: u32 = 48;

    /// Bytes covered by the two descriptors, i.e. the fields' own sizes.
    pub const FIELDS_SIZE: u32 = ReadVbiosDesc::SIZE + FrtsRegionDesc::SIZE;

    pub const fn new(frts_offset: u64) -> Self {
        Self {
            read_vbios: ReadVbiosDesc::display(),
            frts_region: FrtsRegionDesc::new(frts_offset),
        }
    }

    pub fn write(&self, out: &mut [u8]) -> Option<()> {
        if out.len() < Self::SIZE as usize {
            return None;
        }
        self.read_vbios
            .write(&mut out[..ReadVbiosDesc::SIZE as usize])?;
        self.frts_region
            .write(&mut out[ReadVbiosDesc::SIZE as usize..Self::FIELDS_SIZE as usize])?;
        // `portMemCopy` copies `sizeof(frtsCmd)`: zero the 4 alignment bytes too.
        out[Self::FIELDS_SIZE as usize..Self::SIZE as usize].fill(0);
        Some(())
    }
}

/// Picks the signature slot for this GPU's ucode fuse version, matching the loop in
/// `s_prepareForFwsec_TU102`.
///
/// `ucode_fuse_version` is the raw fuse value (the original computes
/// `ucodeVersionVal = 1 << fuse`); `sig_versions` is the VBIOS `vbiosSigVersions`
/// bitmask. Returns the byte offset of the selected signature.
///
/// The original shifts `1 << fuse` without checking the width. A fuse version of 32 or
/// more is rejected here rather than reproducing that undefined shift.
pub fn select_signature_offset(
    ucode_fuse_version: u32,
    sig_versions: u32,
    sig_size: u32,
    signatures_total_size: u32,
) -> Result<u32, NvStatus> {
    if ucode_fuse_version >= 32 {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let mut ucode_version_val = 1u32 << ucode_fuse_version;
    let mut hs_sig_versions = sig_versions;
    if (ucode_version_val & hs_sig_versions) == 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let mut sig_offset = 0u32;
    while (ucode_version_val & hs_sig_versions & 1) == 0 {
        // The original accumulates in `NvU32`, which wraps; the checks after the loop are
        // the ones it applies (`sigOffset >= signaturesTotalSize`, then `portSafeAddU32`),
        // which are reproduced below. Checking the add here would diverge from 580 for
        // inputs the original accepts.
        sig_offset = sig_offset.wrapping_add((hs_sig_versions & 1).wrapping_mul(sig_size));
        hs_sig_versions >>= 1;
        ucode_version_val >>= 1;
    }
    let max = sig_offset.checked_add(sig_size).ok_or(INVALID_OFFSET)?;
    if sig_offset >= signatures_total_size || max > signatures_total_size {
        return Err(INVALID_OFFSET);
    }
    Ok(sig_offset)
}

/// Patches the FWSEC DMEM interface for one command, matching
/// `s_vbiosPatchInterfaceData`.
///
/// The header is a `FALCON_APPLICATION_INTERFACE_HEADER_V1`
/// (`version`, `headerSize`, `entrySize`, `entryCount`) followed immediately by
/// `entryCount` 8-byte `{id, dmemOffset}` entries. The entry with id
/// `INTERFACE_ENTRY_ID_DMEMMAPPER` points at a `FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3`,
/// whose `init_cmd` is set and whose command buffer receives `cmd_buffer`.
///
/// The original bounds-checks `dmemOffset + cmd_buffer.len()` rather than the command
/// buffer offset it copies to; that check is reproduced as-is for parity.
pub fn patch_interface_data(
    dmem: &mut [u8],
    cmd: u32,
    cmd_buffer: &[u8],
    interface_offset: u32,
) -> Result<(), NvStatus> {
    let size = dmem.len() as u32;
    let mut next = interface_offset.checked_add(4).ok_or(INVALID_OFFSET)?;
    if interface_offset >= size || next > size {
        return Err(INVALID_OFFSET);
    }

    let base = interface_offset as usize;
    let entry_count = dmem[base + 3] as u32;
    if entry_count < 2 {
        return Err(INVALID_DATA);
    }

    let mut cur_offset = next;
    let mut dmem_mapper: Option<u32> = None;
    let mut last_entry_offset = 0u32;
    for _ in 0..entry_count {
        if cur_offset >= size {
            return Err(INVALID_OFFSET);
        }
        next = cur_offset.checked_add(8).ok_or(INVALID_OFFSET)?;
        if next > size {
            return Err(INVALID_OFFSET);
        }
        let at = cur_offset as usize;
        let id = u32::from_le_bytes(dmem[at..at + 4].try_into().unwrap());
        let dmem_offset = u32::from_le_bytes(dmem[at + 4..at + 8].try_into().unwrap());
        cur_offset = next;
        last_entry_offset = dmem_offset;

        if id == INTERFACE_ENTRY_ID_DMEMMAPPER {
            if dmem_offset >= size {
                return Err(INVALID_OFFSET);
            }
            let end = dmem_offset
                .checked_add(DMEM_MAPPER_SIZE)
                .ok_or(INVALID_OFFSET)?;
            if end > size {
                return Err(INVALID_OFFSET);
            }
            dmem_mapper = Some(dmem_offset);
        }
    }

    let mapper = dmem_mapper.ok_or(INVALID_DATA)? as usize;
    let init_cmd_at = mapper + DMEM_MAPPER_INIT_CMD_OFFSET as usize;
    dmem[init_cmd_at..init_cmd_at + 4].copy_from_slice(&cmd.to_le_bytes());

    let cmd_in_offset = u32::from_le_bytes(dmem[mapper + 8..mapper + 12].try_into().unwrap());
    // Read only to mirror the original, which logs and continues when the buffer is too small
    // for the command rather than failing.
    let _cmd_in_size = u32::from_le_bytes(dmem[mapper + 12..mapper + 16].try_into().unwrap());

    if cmd_in_offset >= size {
        return Err(INVALID_OFFSET);
    }
    let end = last_entry_offset
        .checked_add(cmd_buffer.len() as u32)
        .ok_or(INVALID_OFFSET)?;
    if end > size {
        return Err(INVALID_OFFSET);
    }

    // Deliberate divergence: the original copies `cmdBufferSize` bytes at
    // `cmd_in_buffer_offset` without checking that destination, so a bad offset there writes
    // past the DMEM mapping. The write is refused here instead.
    let dst = cmd_in_offset as usize;
    let dst_end = dst.checked_add(cmd_buffer.len()).ok_or(INVALID_OFFSET)?;
    if dst_end > dmem.len() {
        return Err(INVALID_OFFSET);
    }
    dmem[dst..dst_end].copy_from_slice(cmd_buffer);
    Ok(())
}

/// Result check `kgspExecuteFwsec_TU102` performs after an FRTS command: the FRTS error
/// code (scratch 0x0E bits 31:16) must be zero, WPR2 must be initialised, and it must
/// sit at the FRTS offset the command asked for.
pub fn verify_frts_wpr2(
    io: &mut impl RegisterIo,
    expected_frts_offset: u64,
) -> Result<(), NvStatus> {
    let scratch = io.read32(NV_PBUS_VBIOS_SCRATCH_FRTS_ERR)?;
    if (scratch >> 16) != 0 {
        return Err(GENERIC);
    }
    let wpr2_hi = io.read32(NV_PFB_PRI_MMU_WPR2_ADDR_HI)?;
    if (wpr2_hi >> 4) == 0 {
        return Err(GENERIC);
    }
    let wpr2_lo = io.read32(NV_PFB_PRI_MMU_WPR2_ADDR_LO)?;
    if (wpr2_lo >> 4) != (expected_frts_offset >> 12) as u32 {
        return Err(GENERIC);
    }
    Ok(())
}

// ----------------------------------------------------------------------------
// The FWSEC ucode in the VBIOS: `vbios_load()` and `fwsec_build()` of PR #25, after
// nouveau's `subdev/bios/{image,bit,fwsec}.c`.

/// `vbios_load()` reads the VBIOS from BAR0 `0x300000` with the ROM shadow off.
pub const VBIOS_SHADOW_BYTES: usize = 0x100_000;

/// Application id of FWSEC in the BIT 'p' falcon ucode table.
const FALCON_APP_FWSEC: u8 = 0x85;

/// A step of the VBIOS walk or the FWSEC descriptor read that failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VbiosError {
    /// A structure the walk follows runs past the end of the shadow.
    Truncated,
    /// No `0xaa55` at offset 0.
    NoRomSignature,
    /// No BIT table (`ff b8 "BIT"`).
    NoBitTable,
    /// No BIT 'p' (falcon ucode) table of version 2.4 or later.
    NoFalconUcodeTable,
    /// The falcon ucode table has no FWSEC (app 0x85) entry.
    NoFwsec,
    /// The FWSEC descriptor is not version 3 with bit 0 set; the version found.
    BadFwsecVersion(u32),
    /// The FWSEC image or signatures run past the shadow or into each other.
    BadFwsecBounds,
}

fn u8_at(bytes: &[u8], at: usize) -> Result<u8, VbiosError> {
    bytes.get(at).copied().ok_or(VbiosError::Truncated)
}

fn u16_at(bytes: &[u8], at: usize) -> Result<u16, VbiosError> {
    let b = bytes.get(at..at + 2).ok_or(VbiosError::Truncated)?;
    Ok(u16::from_le_bytes([b[0], b[1]]))
}

fn u32_at(bytes: &[u8], at: usize) -> Result<u32, VbiosError> {
    let b = bytes.get(at..at + 4).ok_or(VbiosError::Truncated)?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

/// A GA102 VBIOS as read into the BAR0 PROM shadow ([`VBIOS_SHADOW_BYTES`]): its PCI
/// images, its BIT tables and the falcon ucode table entry of FWSEC. Zero-allocation;
/// borrows the shadow.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vbios<'a> {
    bytes: &'a [u8],
    /// Size of the first PCI image, which carries the BIT tables.
    image0_size: usize,
    /// Offset of the first type-0xe0 (EFI) image, where pointers at or beyond `image0_size` land.
    imaged_addr: usize,
    /// Offset of the FWSEC descriptor in the shadow.
    fwsec_desc: usize,
}

impl<'a> Vbios<'a> {
    /// Checks the ROM signature, walks the PCI images (at most 16) to the first EFI image,
    /// finds the BIT table, its 'p' entry and the FWSEC (app 0x85) entry of the falcon
    /// ucode table. Every step PR #25's first on-silicon GA102 boot took.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, VbiosError> {
        if u16_at(bytes, 0).ok() != Some(0xaa55) {
            return Err(VbiosError::NoRomSignature);
        }
        let mut base = 0usize;
        let mut image0_size = 0usize;
        let mut imaged_addr = 0usize;
        for i in 0..16 {
            let Some(sig) = u16_at(bytes, base).ok() else {
                break;
            };
            if !matches!(sig, 0xaa55 | 0xbb77 | 0x4e56) {
                break;
            }
            let p = base + u16_at(bytes, base + 0x18)? as usize;
            let mut size = u16_at(bytes, p + 0x10)? as usize * 512;
            let kind = u8_at(bytes, p + 0x14)?;
            let mut last = u8_at(bytes, p + 0x15)? & 0x80;
            // An NVIDIA PCI data extension ("NPDE") after the image carries the real size and last flag.
            let npde = (p + u16_at(bytes, p + 0xa)? as usize + 0xf) & !0xf;
            if kind != 0x70 && u32_at(bytes, npde).ok() == Some(0x4544_504e) {
                size = u16_at(bytes, npde + 8)? as usize * 512;
                last = u8_at(bytes, npde + 0xa)? & 0x80;
            }
            if i == 0 {
                image0_size = size;
            } else if kind == 0xe0 && imaged_addr == 0 {
                imaged_addr = base;
            }
            if last != 0 || size == 0 {
                break;
            }
            base += size;
        }
        let vb = Self {
            bytes,
            image0_size,
            imaged_addr,
            fwsec_desc: 0,
        };
        let bit = bytes
            .windows(5)
            .position(|w| w == [0xff, 0xb8, b'B', b'I', b'T'])
            .ok_or(VbiosError::NoBitTable)?;
        let ent_len = u8_at(bytes, bit + 9)? as usize;
        let ents = u8_at(bytes, bit + 10)?;
        let mut table = 0usize;
        for i in 0..ents {
            let e = bit + 12 + i as usize * ent_len;
            if u8_at(bytes, e)? == b'p' && u8_at(bytes, e + 1)? == 2 && u16_at(bytes, e + 2)? >= 4 {
                table = vb.vb32(u16_at(bytes, e + 4)? as usize)? as usize;
            }
        }
        if table == 0 {
            return Err(VbiosError::NoFalconUcodeTable);
        }
        let hdr = vb.vb8(table + 1)? as usize;
        let len = vb.vb8(table + 2)? as usize;
        let cnt = vb.vb8(table + 3)?;
        let mut data = 0usize;
        for i in 0..cnt {
            let e = table + hdr + i as usize * len;
            if vb.vb8(e)? == FALCON_APP_FWSEC {
                data = vb.vb32(e + 2)? as usize;
                break;
            }
        }
        if data == 0 {
            return Err(VbiosError::NoFwsec);
        }
        Ok(Self {
            fwsec_desc: vb.translate(data),
            ..vb
        })
    }

    /// `vb_tr()`: a pointer at or beyond the first image lands in the first EFI image.
    fn translate(&self, at: usize) -> usize {
        if at >= self.image0_size && self.imaged_addr != 0 {
            at - self.image0_size + self.imaged_addr
        } else {
            at
        }
    }

    /// Byte reads through a translated pointer, as `vb8()`/`vb16()`/`vb32()` do.
    fn vb8(&self, at: usize) -> Result<u8, VbiosError> {
        u8_at(self.bytes, self.translate(at))
    }
    fn vb32(&self, at: usize) -> Result<u32, VbiosError> {
        Ok(self.vb8(at)? as u32
            | (self.vb8(at + 1)? as u32) << 8
            | (self.vb8(at + 2)? as u32) << 16
            | (self.vb8(at + 3)? as u32) << 24)
    }

    /// The shadow this was parsed from.
    pub const fn bytes(&self) -> &'a [u8] {
        self.bytes
    }
    /// Size of the first PCI image.
    pub const fn image0_size(&self) -> usize {
        self.image0_size
    }
    /// Offset of the first EFI (0xe0) PCI image, 0 when there is none.
    pub const fn imaged_addr(&self) -> usize {
        self.imaged_addr
    }
    /// Offset of the FWSEC descriptor in the shadow.
    pub const fn fwsec_desc(&self) -> usize {
        self.fwsec_desc
    }

    /// Offset of the falcon application-interface header in the FWSEC's DMEM: the
    /// `interface_offset` of [`patch_interface_data`].
    pub fn fwsec_interface_offset(&self) -> Result<u32, VbiosError> {
        u32_at(self.bytes, self.fwsec_desc + 12)
    }

    /// Reads the version-3 FWSEC descriptor into the HS falcon image `fwsec_build()` loads
    /// on SEC2: IMEM (`imem_ls` bytes for `imem_pb`) followed by DMEM (`dmem_ls` bytes for
    /// `dmem_pb`, loaded padded to 256 bytes), with the `sig_nr` 384-byte signatures that
    /// precede it in the descriptor. The boot address is 0.
    pub fn fwsec(&self) -> Result<HsFalconImage<'a>, VbiosError> {
        let d = self.fwsec_desc;
        let hdr = u32_at(self.bytes, d)?;
        if hdr & 1 == 0 || (hdr >> 8) & 0xff != 3 {
            return Err(VbiosError::BadFwsecVersion((hdr >> 8) & 0xff));
        }
        let pkc = u32_at(self.bytes, d + 8)?;
        let imem_ls = u32_at(self.bytes, d + 20)?;
        let dmem_ls = u32_at(self.bytes, d + 32)? as usize;
        let sig_count = u8_at(self.bytes, d + 39)? as u32;
        let image = d + (hdr >> 16) as usize;
        let sigs = d + 0x2c;
        let image_end = image + imem_ls as usize + dmem_ls;
        let sigs_end = sigs + sig_count as usize * HS_SIGNATURE_BYTES;
        if image_end > self.bytes.len() || sigs_end > image {
            return Err(VbiosError::BadFwsecBounds);
        }
        Ok(HsFalconImage {
            image: &self.bytes[image..image_end],
            signatures: &self.bytes[sigs..sigs_end],
            sig_count,
            sig_base_img: imem_ls + pkc,
            imem_base_img: 0,
            imem_base: u32_at(self.bytes, d + 16)?,
            imem_size: imem_ls,
            dmem_base_img: imem_ls,
            dmem_base: u32_at(self.bytes, d + 28)?,
            dmem_size: (dmem_ls as u32 + 0xff) & !0xff,
            boot_addr: 0,
            fuse_ver: u16_at(self.bytes, d + 40)? as u32,
            engine_id: u16_at(self.bytes, d + 36)? as u32,
            ucode_id: u8_at(self.bytes, d + 38)? as u32,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec;
    use std::vec::Vec;

    struct MockRegs {
        regs: [u32; 4],
    }

    impl RegisterIo for MockRegs {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            let i = match offset {
                NV_PBUS_VBIOS_SCRATCH_FRTS_ERR => 0,
                NV_PFB_PRI_MMU_WPR2_ADDR_HI => 1,
                NV_PFB_PRI_MMU_WPR2_ADDR_LO => 2,
                _ => 3,
            };
            Ok(self.regs[i])
        }
        fn write32(&mut self, _offset: u32, _value: u32) -> Result<(), NvStatus> {
            Ok(())
        }
    }

    #[test]
    fn frts_cmd_matches_580_layout() {
        let cmd = FrtsCmd::new(0x0000_0002_1000_0000);
        assert_eq!(FrtsCmd::SIZE, 48);
        assert_eq!(FrtsCmd::FIELDS_SIZE, 44);
        let mut buf = [0u8; 48];
        cmd.write(&mut buf).unwrap();

        let u32_at = |o: usize| u32::from_le_bytes(buf[o..o + 4].try_into().unwrap());
        assert_eq!(u32_at(0), 1); // readVbiosDesc.version
        assert_eq!(u32_at(4), 24); // readVbiosDesc.size
        assert_eq!(u64::from_le_bytes(buf[8..16].try_into().unwrap()), 0); // gfwImageOffset
        assert_eq!(u32_at(16), 0); // gfwImageSize
        assert_eq!(u32_at(20), 2); // flags
        assert_eq!(u32_at(24), 1); // frtsRegionDesc.version
        assert_eq!(u32_at(28), 20); // frtsRegionDesc.size
        assert_eq!(u32_at(32), 0x0021_0000); // frtsOffset >> 12
        assert_eq!(u32_at(36), 0x100); // 1 MiB in 4 KiB
        assert_eq!(u32_at(40), 2); // media FB
        assert_eq!(&buf[44..48], &[0u8; 4]); // sizeof tail padding
    }

    #[test]
    fn frts_result_requires_no_error_and_matching_wpr2() {
        let frts = 0x0000_0002_1000_0000u64;
        let mut regs = MockRegs { regs: [0; 4] };
        // WPR2_ADDR_HI VAL and ADDR_LO VAL are bits [31:4].
        regs.regs[1] = 1 << 4;
        regs.regs[2] = ((frts >> 12) as u32) << 4;
        assert_eq!(verify_frts_wpr2(&mut regs, frts), Ok(()));

        regs.regs[0] = 1 << 16;
        assert!(verify_frts_wpr2(&mut regs, frts).is_err());

        regs.regs[0] = 0;
        regs.regs[1] = 0;
        assert!(verify_frts_wpr2(&mut regs, frts).is_err());

        regs.regs[1] = 1 << 4;
        regs.regs[2] = 0x1234;
        assert!(verify_frts_wpr2(&mut regs, frts).is_err());
    }

    fn build_dmem(entry_count: u8, mapper_offset: u32, cmd_at: u32, cmd_size: u32) -> Vec<u8> {
        let mut dmem = vec![0u8; 0x400];
        let interface_offset = 0x100usize;
        dmem[interface_offset] = 1; // version
        dmem[interface_offset + 1] = 4; // headerSize
        dmem[interface_offset + 2] = 8; // entrySize
        dmem[interface_offset + 3] = entry_count;
        // entries follow the header
        let e0 = interface_offset + 4;
        dmem[e0..e0 + 4].copy_from_slice(&1u32.to_le_bytes()); // some other entry
        dmem[e0 + 4..e0 + 8].copy_from_slice(&0u32.to_le_bytes());
        let e1 = e0 + 8;
        dmem[e1..e1 + 4].copy_from_slice(&INTERFACE_ENTRY_ID_DMEMMAPPER.to_le_bytes());
        dmem[e1 + 4..e1 + 8].copy_from_slice(&mapper_offset.to_le_bytes());
        let m = mapper_offset as usize;
        dmem[m + 8..m + 12].copy_from_slice(&cmd_at.to_le_bytes());
        dmem[m + 12..m + 16].copy_from_slice(&cmd_size.to_le_bytes());
        dmem
    }

    #[test]
    fn interface_patch_sets_init_cmd_and_copies_the_command() {
        let mut dmem = build_dmem(2, 0x200, 0x300, 48);
        let cmd = FrtsCmd::new(0x1000_0000);
        let mut buf = [0u8; 48];
        cmd.write(&mut buf).unwrap();
        patch_interface_data(&mut dmem, FWSEC_CMD_FRTS, &buf, 0x100).unwrap();

        let init = u32::from_le_bytes(dmem[0x200 + 44..0x200 + 48].try_into().unwrap());
        assert_eq!(init, FWSEC_CMD_FRTS);
        assert_eq!(&dmem[0x300..0x300 + 48], &buf);
    }

    #[test]
    fn interface_patch_rejects_missing_mapper_and_bad_offsets() {
        let mut only_one = build_dmem(1, 0x200, 0x300, 48);
        assert_eq!(
            patch_interface_data(&mut only_one, FWSEC_CMD_FRTS, &[0u8; 48], 0x100),
            Err(NvStatus(0x25))
        );

        let mut no_mapper = build_dmem(2, 0x200, 0x300, 48);
        // point the mapper entry at a non-mapper id
        no_mapper[0x10c..0x110].copy_from_slice(&7u32.to_le_bytes());
        assert_eq!(
            patch_interface_data(&mut no_mapper, FWSEC_CMD_FRTS, &[0u8; 48], 0x100),
            Err(NvStatus(0x25))
        );

        let mut bad = build_dmem(2, 0x200, 0x3f0, 48);
        assert_eq!(
            patch_interface_data(&mut bad, FWSEC_CMD_FRTS, &[0u8; 48], 0x400),
            Err(NvStatus(0x1c))
        );
    }

    #[test]
    fn signature_selection_walks_the_fuse_bitmask() {
        // Fuse version 1 -> bit 1; mask has bits 0 and 1 -> second slot.
        assert_eq!(select_signature_offset(1, 0b11, 0x1000, 0x2000), Ok(0x1000));
        // Fuse 0 -> first slot.
        assert_eq!(select_signature_offset(0, 0b11, 0x1000, 0x2000), Ok(0));
        // Mask without this fuse's bit is unsupported.
        assert_eq!(
            select_signature_offset(2, 0b11, 0x1000, 0x2000),
            Err(NvStatus::NOT_SUPPORTED)
        );
        // Offset past the signature blob.
        assert_eq!(
            select_signature_offset(1, 0b11, 0x1000, 0x1000),
            Err(NvStatus(0x1c))
        );
    }

    /// A VBIOS shadow in the layout `vbios_load()` walks: an x86 image of 0x1000 bytes, an
    /// EFI (0xe0) image after it, a BIT table whose 'p' entry points at a falcon ucode
    /// table with one app 0x85, and a version-3 FWSEC descriptor at `desc` (0x400 bytes,
    /// two signatures after byte 44) followed by 0x100 bytes of IMEM and 0x3c0 of DMEM.
    fn vbios(desc: usize) -> Vec<u8> {
        fn put16(v: &mut [u8], at: usize, x: u16) {
            v[at..at + 2].copy_from_slice(&x.to_le_bytes());
        }
        fn put32(v: &mut [u8], at: usize, x: u32) {
            v[at..at + 4].copy_from_slice(&x.to_le_bytes());
        }
        let mut v = vec![0u8; 0x4000];
        put16(&mut v, 0, 0xaa55);
        put16(&mut v, 0x18, 0x40);
        put16(&mut v, 0x4a, 0x10); // no "NPDE" at the aligned end of the PCI data
        put16(&mut v, 0x50, 8); // 8 * 512 bytes
        v[0x54] = 0x00; // x86 image
        v[0x55] = 0x00; // not the last image
        put16(&mut v, 0x1000, 0xbb77);
        put16(&mut v, 0x1018, 0x40);
        put16(&mut v, 0x1050, 8);
        v[0x1054] = 0xe0; // EFI image
        v[0x1055] = 0x80; // last image
        v[0x100..0x105].copy_from_slice(&[0xff, 0xb8, b'B', b'I', b'T']);
        v[0x109] = 0x0c; // BIT entry length
        v[0x10a] = 1; // one entry
        v[0x10c] = b'p'; // falcon ucode table
        v[0x10d] = 2; // version
        put16(&mut v, 0x10e, 4);
        put16(&mut v, 0x110, 0x180); // where the falcon ucode table pointer lives
        put32(&mut v, 0x180, 0x200); // the table
        v[0x200] = 1; // table version
        v[0x201] = 4; // header length
        v[0x202] = 8; // entry length
        v[0x203] = 1; // one application
        v[0x204] = 0x85; // FWSEC
        put32(&mut v, 0x206, desc as u32);
        put32(&mut v, desc, (0x400 << 16) | (3 << 8) | 1);
        put32(&mut v, desc + 8, 0x40); // pkc: signature at DMEM + 0x40
        put32(&mut v, desc + 12, 0x80); // interface header at DMEM + 0x80
        put32(&mut v, desc + 16, 0x1000); // imem_pb
        put32(&mut v, desc + 20, 0x100); // imem_ls
        put32(&mut v, desc + 28, 0x2000); // dmem_pb
        put32(&mut v, desc + 32, 0x3c0); // dmem_ls
        put16(&mut v, desc + 36, 1); // engine: SEC2
        v[desc + 38] = 0x21; // ucode id
        v[desc + 39] = 2; // two signatures
        put16(&mut v, desc + 40, 3); // fuse versions 0 and 1
        for i in 0..2 * HS_SIGNATURE_BYTES {
            v[desc + 0x2c + i] = 0xa5;
        }
        for i in 0..0x4c0 {
            v[desc + 0x400 + i] = i as u8;
        }
        v
    }

    #[test]
    fn vbios_walk_finds_fwsec_and_builds_its_falcon_image() {
        let v = vbios(0x300);
        let bios = Vbios::parse(&v).unwrap();
        assert_eq!(
            (bios.image0_size(), bios.imaged_addr(), bios.fwsec_desc()),
            (0x1000, 0x1000, 0x300)
        );
        let fw = bios.fwsec().unwrap();
        assert_eq!(fw.image, &v[0x700..0xbc0]);
        assert_eq!(fw.signatures, &v[0x32c..0x62c]);
        assert_eq!((fw.sig_count, fw.sig_size()), (2, 384));
        assert_eq!((fw.sig_base_img, fw.dmem_sign()), (0x140, 0x40));
        assert_eq!(
            (fw.imem_base_img, fw.imem_base, fw.imem_size),
            (0, 0x1000, 0x100)
        );
        assert_eq!(
            (fw.dmem_base_img, fw.dmem_base, fw.dmem_size),
            (0x100, 0x2000, 0x400)
        );
        assert_eq!(
            (fw.boot_addr, fw.fuse_ver, fw.engine_id, fw.ucode_id),
            (0, 3, 1, 0x21)
        );

        // The DMEM as loaded (padded to 256 bytes) is what patch_interface_data patches.
        let iface = bios.fwsec_interface_offset().unwrap();
        assert_eq!(iface, 0x80);
        let mut dmem = vec![0u8; fw.dmem_size as usize];
        dmem[..0x3c0].copy_from_slice(&fw.image[fw.dmem_base_img as usize..]);
        dmem[0x80..0x84].copy_from_slice(&[1, 4, 8, 2]); // interface header, two entries
        dmem[0x84..0x88].copy_from_slice(&1u32.to_le_bytes()); // another entry
        dmem[0x8c..0x90].copy_from_slice(&INTERFACE_ENTRY_ID_DMEMMAPPER.to_le_bytes());
        dmem[0x90..0x94].copy_from_slice(&0x200u32.to_le_bytes()); // mapper at DMEM + 0x200
        dmem[0x208..0x20c].copy_from_slice(&0x280u32.to_le_bytes()); // command buffer at +0x280
        let mut cmd = [0u8; 48];
        FrtsCmd::new(0x1_0000_0000).write(&mut cmd).unwrap();
        patch_interface_data(&mut dmem, FWSEC_CMD_FRTS, &cmd, iface).unwrap();
        assert_eq!(&dmem[0x22c..0x230], &FWSEC_CMD_FRTS.to_le_bytes());
        assert_eq!(&dmem[0x280..0x2b0], &cmd);
    }

    #[test]
    fn vbios_walk_names_the_step_that_failed() {
        assert_eq!(
            Vbios::parse(&vbios(0x300)[..0x10]),
            Err(VbiosError::Truncated)
        );
        let mut v = vbios(0x300);
        v[0] = 0;
        assert_eq!(Vbios::parse(&v), Err(VbiosError::NoRomSignature));
        let mut v = vbios(0x300);
        v[0x101] = 0;
        assert_eq!(Vbios::parse(&v), Err(VbiosError::NoBitTable));
        let mut v = vbios(0x300);
        v[0x10d] = 1; // 'p' entry of another version
        assert_eq!(Vbios::parse(&v), Err(VbiosError::NoFalconUcodeTable));
        let mut v = vbios(0x300);
        v[0x204] = 0x84;
        assert_eq!(Vbios::parse(&v), Err(VbiosError::NoFwsec));
        let mut v = vbios(0x300);
        v[0x301] = 2; // descriptor version
        assert_eq!(
            Vbios::parse(&v).unwrap().fwsec(),
            Err(VbiosError::BadFwsecVersion(2))
        );
        let mut v = vbios(0x300);
        v[0x314..0x318].copy_from_slice(&0xffff_0000u32.to_le_bytes()); // imem_ls
        assert_eq!(
            Vbios::parse(&v).unwrap().fwsec(),
            Err(VbiosError::BadFwsecBounds)
        );
        let mut v = vbios(0x300);
        v[0x327] = 9; // nine signatures would run into the image
        assert_eq!(
            Vbios::parse(&v).unwrap().fwsec(),
            Err(VbiosError::BadFwsecBounds)
        );
    }
}
