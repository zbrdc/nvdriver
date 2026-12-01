//! Driver-side HS boot of a Falcon on GA102 (the GSP booter and FWSEC, both on SEC2),
//! after `flcn_select`, `flcn_wait_scrub`, `flcn_reset`, `flcn_dma_wr`, `hsfw_sig_idx`,
//! `hsfw_patch` and `hsfw_boot` of nvdriver PR #25 (`kernel-open/nvidia/ga102_gsp.c`,
//! MIT), the first on-silicon GA102 GSP boot. The driver DMA-loads the signed code and
//! data into the Falcon, patches in the production signature the chip's fuses select,
//! and starts the CPU; once it halts, the mailboxes carry the result.
//!
//! Waits spend the C's microsecond budgets through [`HsBootHost::delay_us`].

use crate::gpu::gsp_boot::riscv_reg::{NV_PFB_PRI_MMU_WPR2_ADDR_HI, NV_PGSP_FALCON_OS};
use crate::gpu::gsp_boot_images::HsFalconImage;
use crate::gpu::gsp_fwsec::verify_frts_wpr2;
use crate::gpu::registers::RegisterIo;
use nv_rs_abi::NvStatus;

/// BAR0 base of the GSP's Falcon, the one the RISC-V core runs in.
pub const GSP_FLCN: u32 = 0x11_0000;
/// BAR0 base of SEC2.
pub const SEC2_FLCN: u32 = 0x84_0000;
/// The Falcon2 / RISC-V register block of a Falcon sits at its base + 0x1000.
pub const RV: u32 = 0x1000;
/// The BROM fuse-version register of ucode `n` on SEC2 is `0x824140 + (n - 1) * 4`, on
/// an engine with bit 0x4 of its engine id `0x824100`, and for the GSP's FWSEC
/// `0x8241c0` (`hsfw_sig_idx` reads them).
const BROM_FUSE_SEC2: u32 = 0x824_140;
const BROM_FUSE_0X4: u32 = 0x824_100;
const BROM_FUSE_FWSEC: u32 = 0x824_1c0;

/// `NV_ERR_TIMEOUT`: a wait spent its budget.
pub const TIMEOUT: NvStatus = NvStatus(0x65);
/// `NV_ERR_INVALID_DATA`: the fuses select no signature the image carries.
pub const INVALID_DATA: NvStatus = NvStatus(0x25);
/// `NV_ERR_GENERIC`: the Falcon halted with an unexpected mailbox 0.
pub const GENERIC: NvStatus = NvStatus(0xffff);

/// What the boot needs from its host beyond the registers.
pub trait HsBootHost: RegisterIo {
    /// Busy-waits `us` microseconds.
    fn delay_us(&mut self, us: u32);
    /// Makes the load buffer at `addr`, just patched by `hsfw_boot`, visible to the
    /// Falcon's DMA reads. Hosts whose buffer the device reads coherently need nothing.
    fn sync_load(&mut self, _addr: u64, _bytes: &[u8]) -> Result<(), NvStatus> {
        Ok(())
    }
}

fn rd(io: &mut impl HsBootHost, base: u32, off: u32) -> Result<u32, NvStatus> {
    io.read32(base + off)
}

fn wr(io: &mut impl HsBootHost, base: u32, off: u32, value: u32) -> Result<(), NvStatus> {
    io.write32(base + off, value)
}

/// `fmask`: replaces the bits of `mask` with `value`.
fn mask(
    io: &mut impl HsBootHost,
    base: u32,
    off: u32,
    mask: u32,
    value: u32,
) -> Result<(), NvStatus> {
    let r = rd(io, base, off)?;
    wr(io, base, off, (r & !mask) | (value & mask))
}

/// `POLL_US`: reads `off` every `step_us` until `pred` holds or `us` is spent.
fn poll_us(
    io: &mut impl HsBootHost,
    base: u32,
    off: u32,
    us: u32,
    step_us: u32,
    pred: impl Fn(u32) -> bool,
) -> Result<bool, NvStatus> {
    let mut spent = 0;
    loop {
        if pred(rd(io, base, off)?) {
            return Ok(true);
        }
        if spent >= us {
            return Ok(false);
        }
        io.delay_us(step_us);
        spent += step_us;
    }
}

/// `flcn_select`: clears the Falcon's RISC-V window select (`RV + 0x668`) when set.
fn flcn_select(io: &mut impl HsBootHost, base: u32) -> Result<(), NvStatus> {
    if rd(io, base, RV + 0x668)? & 0x10 != 0 {
        wr(io, base, RV + 0x668, 0)?;
        if !poll_us(io, base, RV + 0x668, 10_000, 1, |r| r & 1 != 0)? {
            return Err(TIMEOUT);
        }
    }
    Ok(())
}

/// `flcn_wait_scrub`: until the scrub-done bit of `0x0f4` drops.
fn flcn_wait_scrub(io: &mut impl HsBootHost, base: u32) -> Result<(), NvStatus> {
    rd(io, base, 0x040)?;
    if poll_us(io, base, 0x0f4, 20_000, 1, |r| r & 0x1000 == 0)? {
        Ok(())
    } else {
        Err(TIMEOUT)
    }
}

fn flcn_reset_eng(io: &mut impl HsBootHost, base: u32) -> Result<(), NvStatus> {
    rd(io, base, 0x0f4)?;
    // reset_prep: no error when the budget runs out, as in the C.
    poll_us(io, base, 0x0f4, 150, 1, |r| r & 0x8000_0000 != 0)?;
    mask(io, base, 0x3c0, 1, 1)?;
    io.delay_us(10);
    mask(io, base, 0x3c0, 1, 0)?;
    flcn_wait_scrub(io, base)
}

/// `flcn_reset`: disables the Falcon, resets it twice (scrubbing its memories), and
/// writes `PMC_BOOT_0` (BAR0 + 0) into its `0x084` register.
pub fn flcn_reset(io: &mut impl HsBootHost, base: u32) -> Result<(), NvStatus> {
    flcn_select(io, base)?;
    mask(io, base, 0x048, 3, 0)?;
    wr(io, base, 0x014, 0xffff_ffff)?;
    flcn_reset_eng(io, base)?;
    flcn_reset_eng(io, base)?;
    flcn_select(io, base)?;
    flcn_wait_scrub(io, base)?;
    let boot0 = io.read32(0)?;
    wr(io, base, 0x084, boot0)
}

/// One `flcn_dma_wr`: `len` bytes (a multiple of 256) of the buffer at bus address
/// `addr`, in 256-byte blocks. The blocks read from the image's `base` offset in the
/// buffer; `relative` rebases the DMA address to that offset, so each block's source
/// field counts from zero instead (`dmem`); the field is otherwise the offset itself
/// (`imem`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DmaCopy {
    base: u32,
    relative: bool,
    dst: u32,
    len: u32,
    cmd: u32,
}

impl DmaCopy {
    /// The image's code (`imem_base_img`), written at `imem_base` with the IMEM and
    /// secure command bits.
    pub fn imem(fw: &HsFalconImage) -> Result<Self, NvStatus> {
        // (ilog2(256) - 2) << 8 | IMEM | secure.
        Self::new(
            fw.imem_base_img,
            false,
            fw.imem_base,
            fw.imem_size,
            (6 << 8) | 0x10 | 0x04,
        )
    }

    /// The image's data (`dmem_base_img`), written at `dmem_base`.
    pub fn dmem(fw: &HsFalconImage) -> Result<Self, NvStatus> {
        Self::new(fw.dmem_base_img, true, fw.dmem_base, fw.dmem_size, 6 << 8)
    }

    fn new(base: u32, relative: bool, dst: u32, len: u32, cmd: u32) -> Result<Self, NvStatus> {
        if len == 0 || len & 0xff != 0 {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        Ok(Self {
            base,
            relative,
            dst,
            len,
            cmd,
        })
    }
}

fn flcn_dma_wr(
    io: &mut impl HsBootHost,
    base: u32,
    addr: u64,
    copy: &DmaCopy,
) -> Result<(), NvStatus> {
    let start = if copy.relative { copy.base } else { 0 };
    let addr = addr + start as u64;
    wr(io, base, 0x110, (addr >> 8) as u32)?;
    wr(io, base, 0x128, ((addr >> 40) as u32) & 0x1ff)?;
    let mut src = copy.base;
    let mut dst = copy.dst;
    let mut left = copy.len;
    while left >= 256 {
        wr(io, base, 0x114, dst)?;
        wr(io, base, 0x11c, src - start)?;
        wr(io, base, 0x118, copy.cmd)?;
        if !poll_us(io, base, 0x118, 10_000, 1, |r| r & 2 != 0)? {
            return Err(TIMEOUT);
        }
        src += 256;
        dst += 256;
        left -= 256;
    }
    Ok(())
}

fn dma_image(
    io: &mut impl HsBootHost,
    base: u32,
    addr: u64,
    fw: &HsFalconImage,
) -> Result<(), NvStatus> {
    flcn_dma_wr(io, base, addr, &DmaCopy::imem(fw)?)?;
    flcn_dma_wr(io, base, addr, &DmaCopy::dmem(fw)?)
}

/// `hsfw_sig_idx`: which of the image's signatures the chip's fuses select, from the
/// BROM fuse-version register of the image's ucode. A booter carries the signature at
/// `fuse_ver - fls(reg)`, or the last one when the register is clear; FWSEC walks the
/// register's version bit against the image's version mask.
pub fn hsfw_sig_idx(io: &mut impl RegisterIo, fw: &HsFalconImage) -> Result<u32, NvStatus> {
    let slot = (fw.ucode_id.checked_sub(1)).ok_or(NvStatus::INVALID_ARGUMENT)? * 4;
    let fls = |r: u32| 32 - r.leading_zeros();
    if fw.engine_id & 0x400 != 0 {
        let reg = io.read32(BROM_FUSE_FWSEC + slot)?;
        let mut regv = if reg == 0 { 1 } else { 1 << fls(reg) };
        let mut sigv = fw.fuse_ver;
        if regv & sigv == 0 {
            return Err(INVALID_DATA);
        }
        let mut idx = 0;
        while regv & sigv & 1 == 0 {
            idx += sigv & 1;
            regv >>= 1;
            sigv >>= 1;
        }
        return Ok(idx);
    }
    let reg = if fw.engine_id & 0x1 != 0 {
        io.read32(BROM_FUSE_SEC2 + slot)?
    } else if fw.engine_id & 0x4 != 0 {
        io.read32(BROM_FUSE_0X4 + slot)?
    } else {
        return Err(NvStatus::NOT_SUPPORTED);
    };
    if reg == 0 {
        return Ok(fw.sig_count - 1);
    }
    let v = fls(reg);
    if fw.fuse_ver < v {
        return Err(INVALID_DATA);
    }
    Ok(fw.fuse_ver - v)
}

/// The buffer an image is DMA-loaded from: its bus address and its bytes, the image
/// copied at its IMEM/DMEM offsets and zero-padded to [`load_buffer_len`].
#[derive(Debug)]
pub struct LoadBuffer<'a> {
    pub addr: u64,
    pub bytes: &'a mut [u8],
}

/// The bytes `hsfw_boot` DMAs.
pub fn load_buffer_len(fw: &HsFalconImage) -> usize {
    (fw.dmem_base_img + fw.dmem_size).max(fw.imem_base_img + fw.imem_size) as usize
}

/// `hsfw_patch`: copies the signature the fuses select into the load buffer at
/// `sig_base_img`.
pub fn hsfw_patch(
    io: &mut impl RegisterIo,
    fw: &HsFalconImage,
    load: &mut [u8],
) -> Result<(), NvStatus> {
    let idx = hsfw_sig_idx(io, fw)? as usize;
    if idx >= fw.sig_count as usize {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let sig_size = fw.sig_size();
    let at = fw.sig_base_img as usize;
    let sig = idx * sig_size;
    let Some(dst) = load.get_mut(at..at + sig_size) else {
        return Err(INVALID_DATA);
    };
    let Some(src) = fw.signatures.get(sig..sig + sig_size) else {
        return Err(INVALID_DATA);
    };
    crate::gpu::gsp_transport::copy_bytes(dst, src);
    Ok(())
}

/// The mailboxes written before the start. `mbox0` becomes `0xcafebeef` when `None`
/// (FWSEC takes no argument); `mbox1` is left untouched when `None`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mailboxes {
    pub mbox0: Option<u32>,
    pub mbox1: Option<u32>,
}

/// `hsfw_boot`: patches the signature into `load`, resets the Falcon at `base`, DMAs
/// the image in, programs the signature address, engine and ucode ids and the
/// mailboxes, starts the CPU at `boot_addr` and waits up to 2 s for it to halt. Returns
/// the mailboxes as read at the halt; `mbox0` must equal `mbox0_ok`.
pub fn hsfw_boot(
    io: &mut impl HsBootHost,
    base: u32,
    fw: &HsFalconImage,
    load: LoadBuffer<'_>,
    mbox: Mailboxes,
    mbox0_ok: u32,
) -> Result<(u32, u32), NvStatus> {
    if load.bytes.len() < load_buffer_len(fw) {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    hsfw_patch(io, fw, load.bytes)?;
    io.sync_load(load.addr, load.bytes)?;
    flcn_reset(io, base)?;
    mask(io, base, 0x624, 0x80, 0x80)?;
    wr(io, base, 0x10c, 0)?;
    mask(io, base, 0x600, 0x10007, (1 << 2) | 1)?;
    dma_image(io, base, load.addr, fw)?;
    wr(io, base, RV + 0x210, fw.dmem_sign())?;
    wr(io, base, RV + 0x19c, fw.engine_id)?;
    wr(io, base, RV + 0x198, fw.ucode_id)?;
    wr(io, base, RV + 0x180, 1)?;
    wr(io, base, 0x040, mbox.mbox0.unwrap_or(0xcafe_beef))?;
    if let Some(m1) = mbox.mbox1 {
        wr(io, base, 0x044, m1)?;
    }
    wr(io, base, 0x104, fw.boot_addr)?;
    wr(io, base, 0x100, 2)?;
    if !poll_us(io, base, 0x100, 2_000_000, 100, |r| r & 0x10 != 0)? {
        return Err(TIMEOUT);
    }
    let out = (rd(io, base, 0x040)?, rd(io, base, 0x044)?);
    if out.0 != mbox0_ok {
        return Err(GENERIC);
    }
    Ok(out)
}

/// `fwsec_frts`: runs the VBIOS FWSEC (patched with its FRTS command, `gsp_fwsec`) on the
/// GSP Falcon when WPR2 is not up yet, then checks the FRTS result: no error in the
/// scratch register and WPR2 at the FRTS offset (`verify_frts_wpr2`).
pub fn fwsec_frts(
    io: &mut impl HsBootHost,
    fw: &HsFalconImage,
    load: LoadBuffer<'_>,
    frts_offset: u64,
) -> Result<(), NvStatus> {
    if io.read32(NV_PFB_PRI_MMU_WPR2_ADDR_HI)? != 0 {
        return Err(NvStatus::STATE_IN_USE);
    }
    hsfw_boot(
        io,
        GSP_FLCN,
        fw,
        load,
        Mailboxes {
            mbox0: Some(0),
            mbox1: None,
        },
        0,
    )?;
    verify_frts_wpr2(io, frts_offset)
}

/// `gsp_reset_riscv`: the GSP Falcon's engine reset, then its RISC-V core selected
/// (`RV + 0x668` = 0x111), where the booter's bootloader runs.
pub fn gsp_reset_riscv(io: &mut impl HsBootHost) -> Result<(), NvStatus> {
    flcn_reset_eng(io, GSP_FLCN)?;
    mask(io, GSP_FLCN, RV + 0x668, 0x111, 0x111)
}

/// The booter as the GSP-RM start on a GA102 booted from HS, the trigger of
/// `gsp_transport::execute_gsp_boot_with_trigger`: the libos boot arguments' address in
/// the GSP Falcon's mailboxes, the booter on SEC2 with the WPR meta address, the RISC-V
/// bootloader's app version in `FALCON_OS`, and the RISC-V core active (`RV + 0x388` bit
/// 7).
pub fn booter_load(
    io: &mut impl HsBootHost,
    booter: &HsFalconImage,
    load: LoadBuffer<'_>,
    wpr_meta_addr: u64,
    libos_args_addr: u64,
    app_version: u32,
) -> Result<(), NvStatus> {
    wr(io, GSP_FLCN, 0x040, libos_args_addr as u32)?;
    wr(io, GSP_FLCN, 0x044, (libos_args_addr >> 32) as u32)?;
    let mbox = Mailboxes {
        mbox0: Some(wpr_meta_addr as u32),
        mbox1: Some((wpr_meta_addr >> 32) as u32),
    };
    hsfw_boot(io, SEC2_FLCN, booter, load, mbox, 0)?;
    wr(io, GSP_FLCN, NV_PGSP_FALCON_OS - GSP_FLCN, app_version)?;
    if rd(io, GSP_FLCN, RV + 0x388)? & 0x80 == 0 {
        return Err(GENERIC);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::gpu::gsp_boot::riscv_reg::NV_PFB_PRI_MMU_WPR2_ADDR_LO;
    use std::collections::BTreeMap;
    use std::vec;
    use std::vec::Vec;

    /// SEC2's registers over BAR0, PMC_BOOT_0, and one BROM fuse-version register. The
    /// Falcon answers the RISC-V window select at once, reads with its scrub-done bit
    /// clear and its reset-prep bit clear, and its DMA done; a started Falcon halts at
    /// once with `halt_mbox0` in mailbox 0, or never halts when `halt_mbox0` is `None`.
    /// Every DMA block is recorded as `(dst, src, cmd)`.
    #[derive(Default)]
    struct Fake {
        regs: BTreeMap<u32, u32>,
        pub dma: Vec<(u32, u32, u32)>,
        pub writes: Vec<(u32, u32)>,
        halt_mbox0: Option<u32>,
        /// FWSEC on the GSP Falcon raises WPR2 at this offset.
        frts: Option<u64>,
        /// The booter on SEC2 leaves the GSP's RISC-V core active.
        riscv_active: bool,
        delayed_us: u32,
        reads: u32,
    }

    impl Fake {
        fn new(halt_mbox0: Option<u32>) -> Self {
            let mut f = Self {
                halt_mbox0,
                ..Default::default()
            };
            f.regs.insert(0, 0x1720_0000);
            f
        }
        fn set(&mut self, at: u32, v: u32) {
            self.regs.insert(at, v);
        }
    }

    impl RegisterIo for Fake {
        fn read32(&mut self, at: u32) -> Result<u32, NvStatus> {
            self.reads += 1;
            let off = at & 0xfff;
            let v = match off {
                0x0f4 => self.regs.get(&at).copied().unwrap_or(0) & !0x8000_0000,
                0x118 => 0x2,
                _ => self.regs.get(&at).copied().unwrap_or(0),
            };
            // A started Falcon halts at once with its result in mailbox 0 (never
            // when `halt_mbox0` is `None`); FWSEC on the GSP Falcon raises WPR2 at
            // `frts`; the booter on SEC2 activates the GSP's RISC-V core.
            let base = at & !0xfff;
            if at == base + 0x100 && v & 2 != 0 {
                if let Some(m0) = self.halt_mbox0 {
                    self.set(base + 0x100, 0x12);
                    self.set(base + 0x040, m0);
                    self.set(base + 0x044, 0x5555_5555);
                }
                if base == GSP_FLCN {
                    if let Some(frts) = self.frts {
                        self.set(NV_PFB_PRI_MMU_WPR2_ADDR_LO, (frts >> 8) as u32);
                        self.set(NV_PFB_PRI_MMU_WPR2_ADDR_HI, (frts >> 28) as u32);
                    }
                } else if base == SEC2_FLCN && self.riscv_active {
                    self.set(GSP_FLCN + RV + 0x388, 0x80);
                }
            }
            Ok(v)
        }
        fn write32(&mut self, at: u32, value: u32) -> Result<(), NvStatus> {
            // Each block is written as DST, SRC, CMD; record it as one tuple. A window
            // select completes at once (bit 0 reads set).
            match at & 0xfff {
                0x114 => self.dma.push((value, 0, 0)),
                0x11c => self.dma.last_mut().expect("DST before SRC").1 = value,
                0x118 => self.dma.last_mut().expect("DST before CMD").2 = value,
                0x668 => self.set(at, value | 1),
                _ => self.set(at, value),
            }
            self.writes.push((at, value));
            Ok(())
        }
    }

    impl HsBootHost for Fake {
        fn delay_us(&mut self, us: u32) {
            self.delayed_us += us;
        }
    }

    const fn signatures() -> [u8; 768] {
        let mut s = [0xa5; 768];
        let mut i = 384;
        while i < 768 {
            s[i] = 0x5a;
            i += 1;
        }
        s
    }

    /// A booter-shaped image: 0x200 of IMEM at +0x100, 0x200 of DMEM at +0x300, the
    /// signature at DMEM + 0x10, two 384-byte signatures.
    fn image(bytes: &'static [u8; 0x500]) -> HsFalconImage<'static> {
        static SIGS: [u8; 768] = signatures();
        HsFalconImage {
            image: bytes,
            signatures: &SIGS,
            sig_count: 2,
            sig_base_img: 0x310,
            imem_base_img: 0x100,
            imem_base: 0,
            imem_size: 0x200,
            dmem_base_img: 0x300,
            dmem_base: 0,
            dmem_size: 0x200,
            boot_addr: 0x100,
            fuse_ver: 1,
            engine_id: 1,
            ucode_id: 3,
        }
    }

    const BYTES: [u8; 0x500] = [0x3c; 0x500];

    fn load(fw: &HsFalconImage<'static>, len: usize) -> Vec<u8> {
        let mut load = vec![0u8; len];
        load[..fw.image.len()].copy_from_slice(fw.image);
        load
    }

    #[test]
    fn boot_programs_the_falcon_and_returns_the_mailboxes() {
        let fw = image(&BYTES);
        let mut load = load(&fw, load_buffer_len(&fw));
        let mut io = Fake::new(Some(0));
        io.set(SEC2_FLCN + RV + 0x668, 0x10); // RISC-V window selected: cleared first
        io.set(BROM_FUSE_SEC2 + 2 * 4, 1); // ucode 3: fuse version 1

        let out = hsfw_boot(
            &mut io,
            SEC2_FLCN,
            &fw,
            LoadBuffer {
                addr: 0x1_2345_6700,
                bytes: &mut load,
            },
            Mailboxes {
                mbox0: Some(0xfeed_0000),
                mbox1: Some(0x7),
            },
            0,
        )
        .unwrap();

        assert_eq!(out, (0, 0x5555_5555));
        // Signature 0 patched at sig_base_img, over the 0x3c filler.
        assert_eq!(&load[0x300..0x310], &[0x3c; 16]);
        assert_eq!(&load[0x310..0x310 + 384], &[0xa5; 384]);
        assert_eq!(&load[0x310 + 384..0x500], &[0x3c; 0x500 - 0x310 - 384]);
        // Two secure IMEM blocks (from +0x100, the code's offset in the image) then two
        // DMEM blocks (the DMA base already at +0x300).
        let imem_cmd = 0x600 | 0x10 | 0x04;
        assert_eq!(
            io.dma,
            vec![
                (0, 0x100, imem_cmd),
                (0x100, 0x200, imem_cmd),
                (0, 0, 0x600),
                (0x100, 0x100, 0x600)
            ]
        );
        let r = |off: u32| io.regs[&(SEC2_FLCN + off)];
        // The DMA base register keeps the last pass's: the buffer plus the DMEM offset.
        assert_eq!(r(0x110), ((0x1_2345_6700_u64 + 0x300) >> 8) as u32);
        assert_eq!(r(0x128), 0);
        assert_eq!(r(RV + 0x668), 1);
        assert_eq!(r(0x048) & 3, 0);
        assert_eq!(r(0x014), 0xffff_ffff);
        assert_eq!((r(0x3c0), r(0x084)), (0, 0x1720_0000));
        assert_eq!(r(0x624) & 0x80, 0x80);
        assert_eq!(r(0x10c), 0);
        assert_eq!(r(0x600) & 0x10007, 5);
        assert_eq!(r(RV + 0x210), 0x10);
        assert_eq!((r(RV + 0x19c), r(RV + 0x198), r(RV + 0x180)), (1, 3, 1));
        assert_eq!((r(0x040), r(0x044)), (0, 0x5555_5555));
        assert_eq!((r(0x104), r(0x100)), (0x100, 0x12));
        // Two reset-prep budgets and their two 10 us resets; the halt wait's first read
        // still sees the CPU running (one 100 us step); every other wait is done at once.
        assert_eq!(io.delayed_us, 420);
        assert!(io.reads < 400);
    }

    #[test]
    fn absent_mailboxes_take_the_c_defaults() {
        let fw = image(&BYTES);
        let mut load = load(&fw, load_buffer_len(&fw));
        let mut io = Fake::new(Some(0xcafe_beef));
        hsfw_boot(
            &mut io,
            SEC2_FLCN,
            &fw,
            LoadBuffer {
                addr: 0,
                bytes: &mut load,
            },
            Mailboxes {
                mbox0: None,
                mbox1: None,
            },
            0xcafe_beef,
        )
        .unwrap();
        // mbox0 written as the C's default; mbox1 never written (the halt sets it).
        assert!(io.writes.contains(&(SEC2_FLCN + 0x040, 0xcafe_beef)));
        assert!(!io.writes.iter().any(|w| w.0 == SEC2_FLCN + 0x044));
    }

    #[test]
    fn boot_fails_closed_on_a_timeout_or_a_bad_signature() {
        let fw = image(&BYTES);
        let mut load = load(&fw, load_buffer_len(&fw));
        let boot = |io: &mut Fake, bytes: &mut [u8]| {
            hsfw_boot(
                io,
                SEC2_FLCN,
                &fw,
                LoadBuffer { addr: 0, bytes },
                Mailboxes {
                    mbox0: None,
                    mbox1: None,
                },
                0,
            )
        };

        // Never halts: 2 s of 100 us waits, after the two 150 us reset-prep budgets.
        let mut io = Fake::new(None);
        assert_eq!(boot(&mut io, &mut load), Err(TIMEOUT));
        assert_eq!(io.delayed_us, 2_000_320);

        // Halts with another mailbox 0.
        let mut io = Fake::new(Some(0xbad));
        assert_eq!(boot(&mut io, &mut load), Err(GENERIC));

        // The fuse register names a version above the image's.
        let mut io = Fake::new(Some(0));
        io.set(BROM_FUSE_SEC2 + 2 * 4, 4);
        assert_eq!(boot(&mut io, &mut load), Err(INVALID_DATA));
        assert!(io.dma.is_empty());

        // A load buffer too small for the padded DMEM, or a size no multiple of 256.
        let mut io = Fake::new(Some(0));
        assert_eq!(
            boot(&mut io, &mut load[..0x4ff]),
            Err(NvStatus::INVALID_ARGUMENT)
        );
        assert_eq!(io.regs.keys().collect::<Vec<_>>(), vec![&0]);
        let mut small = image(&BYTES);
        small.imem_size = 0x180;
        let mut io = Fake::new(Some(0));
        assert_eq!(
            hsfw_boot(
                &mut io,
                SEC2_FLCN,
                &small,
                LoadBuffer {
                    addr: 0,
                    bytes: &mut load
                },
                Mailboxes {
                    mbox0: None,
                    mbox1: None
                },
                0
            ),
            Err(NvStatus::INVALID_ARGUMENT)
        );
        assert!(io.dma.is_empty());
    }

    #[test]
    fn fwsec_frts_boots_the_gsp_falcon_unless_wpr2_is_up() {
        let fw = image(&BYTES);
        let mut load = load(&fw, load_buffer_len(&fw));
        let frts = 0x2_1000_0000_u64;

        // WPR2 already up: refused before any register is touched.
        let mut io = Fake::new(Some(0));
        io.set(NV_PFB_PRI_MMU_WPR2_ADDR_HI, 0x2);
        assert_eq!(
            fwsec_frts(
                &mut io,
                &fw,
                LoadBuffer {
                    addr: 0,
                    bytes: &mut load
                },
                frts
            ),
            Err(NvStatus::STATE_IN_USE)
        );
        assert_eq!(
            io.regs.keys().collect::<Vec<_>>(),
            vec![&0, &NV_PFB_PRI_MMU_WPR2_ADDR_HI]
        );

        // The FRTS run raises WPR2 at the FRTS offset.
        let mut io = Fake::new(Some(0));
        io.frts = Some(frts);
        fwsec_frts(
            &mut io,
            &fw,
            LoadBuffer {
                addr: 0,
                bytes: &mut load,
            },
            frts,
        )
        .unwrap();
        assert!(io.writes.contains(&(GSP_FLCN + 0x040, 0)));
        assert_eq!(io.dma.len(), 4);

        // WPR2 somewhere else than asked for.
        let mut io = Fake::new(Some(0));
        io.frts = Some(frts + 0x10_0000);
        assert_eq!(
            fwsec_frts(
                &mut io,
                &fw,
                LoadBuffer {
                    addr: 0,
                    bytes: &mut load
                },
                frts
            ),
            Err(GENERIC)
        );
    }

    #[test]
    fn booter_load_starts_the_riscv_core() {
        let booter = image(&BYTES);
        let mut load = load(&booter, load_buffer_len(&booter));
        let start = |io: &mut Fake, bytes: &mut [u8]| {
            booter_load(
                io,
                &booter,
                LoadBuffer { addr: 0, bytes },
                0x1_0000_0000,
                0x2_0000_0000,
                0x5800_0000,
            )
        };

        // RISC-V stays inactive: the OS version is written, then refused.
        let mut io = Fake::new(Some(0));
        assert_eq!(start(&mut io, &mut load), Err(GENERIC));
        assert!(io.writes.contains(&(GSP_FLCN + 0x080, 0x5800_0000)));

        let mut io = Fake::new(Some(0));
        io.riscv_active = true;
        start(&mut io, &mut load).unwrap();
        // The libos boot arguments in the GSP Falcon's mailboxes, then the booter on
        // SEC2 with the WPR meta address, then the OS version.
        let gsp = [
            GSP_FLCN + 0x040,
            GSP_FLCN + 0x044,
            SEC2_FLCN + 0x040,
            SEC2_FLCN + 0x044,
            GSP_FLCN + 0x080,
        ];
        let written: Vec<(u32, u32)> = io
            .writes
            .iter()
            .filter(|w| gsp.contains(&w.0))
            .copied()
            .collect();
        assert_eq!(
            written,
            vec![
                (GSP_FLCN + 0x040, 0),
                (GSP_FLCN + 0x044, 2),
                (SEC2_FLCN + 0x040, 0),
                (SEC2_FLCN + 0x044, 1),
                (GSP_FLCN + 0x080, 0x5800_0000)
            ]
        );
        assert_eq!(io.dma.len(), 4);
    }

    #[test]
    fn reset_riscv_selects_the_core() {
        let mut io = Fake::new(Some(0));
        gsp_reset_riscv(&mut io).unwrap();
        assert_eq!(io.regs[&(GSP_FLCN + RV + 0x668)], 0x111);
        assert_eq!(io.delayed_us, 160);
    }

    #[test]
    fn fwsec_signature_walks_the_version_mask() {
        let mut fw = image(&BYTES);
        fw.engine_id = 0x1400;
        fw.ucode_id = 0x21;
        fw.fuse_ver = 0b011;
        let mut io = Fake::new(Some(0));
        io.set(BROM_FUSE_FWSEC + 0x20 * 4, 0b10); // register version 1: bit above it is 0b100
                                                  // Neither mask bit 0 nor 1 meets 0b100 ...
        assert_eq!(hsfw_sig_idx(&mut io, &fw), Err(INVALID_DATA));
        fw.fuse_ver = 0b101;
        // ... bit 2 does, after one slot of the mask (bit 0).
        assert_eq!(hsfw_sig_idx(&mut io, &fw), Ok(1));
        fw.engine_id = 0x8;
        assert_eq!(hsfw_sig_idx(&mut io, &fw), Err(NvStatus::NOT_SUPPORTED));
        fw.ucode_id = 0;
        fw.engine_id = 1;
        assert_eq!(hsfw_sig_idx(&mut io, &fw), Err(NvStatus::INVALID_ARGUMENT));
    }
}
