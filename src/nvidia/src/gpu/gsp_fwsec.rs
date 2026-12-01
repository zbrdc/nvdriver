//! FWSEC command preparation for GSP boot (FRTS / SB), matching 580.178.04.
//!
//! Sources: `kgspPrepareForFwsecFrts_TU102`, `s_prepareForFwsec_TU102`,
//! `s_vbiosPatchInterfaceData` and `kgspExecuteFwsec_TU102` in
//! `kernel_gsp_frts_tu102.c` (NVIDIA open-gpu-kernel-modules, tag 580.178.04, MIT).
//!
//! The FWSEC ucode itself comes from the GPU VBIOS, which this tree does not carry,
//! so the pieces implemented here are the ones that can be checked offline: the
//! command encoding, the DMEM interface patch, the signature-selection loop, and the
//! post-run FRTS/WPR2 result check. Booting FWSEC on SEC2 is not wired up yet.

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
}
