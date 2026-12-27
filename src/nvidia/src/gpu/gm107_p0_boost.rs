//! First GM107 graphics PLL operating point for the EVGA GTX 750 Ti
//! (10de:1380, 3842:3751). The 2,039,000 kHz VBIOS point drives the
//! graphics clock through a divide-by-two path. Its HUBK07 and HUBK06
//! targets use the ROM's 92% and 90% ratios.
//!
//! The caller must own exclusive clock, voltage and register access from
//! boost through restore, including against firmware and other clock owners.
//! The initial routes are checked against the captured board state. The
//! caller supplies the PCI identity from the same device as the backend and
//! retains its ownership until the saved state is restored or invalidated
//! by reset, removal, or loss of exclusive access.

use super::hbm_clock::is_bus_error;
use super::registers::RegisterIo;
use nv_rs_abi::NvStatus;

const BOOT0: u32 = 0x000000;
const PWM_PERIOD: u32 = 0x020340;
const PWM_DUTY: u32 = 0x020344;
const PWM_PENDING: u32 = 1 << 31;
const PERIOD: u32 = 96;
const BOOT_DUTY: u32 = 0x3a;
const BOOST_DUTY: u32 = 0x48; // 1.050 V per this board's voltage table
const VOLTAGE_SETTLE_US: u32 = 2_000;

const GPC_PLL: u32 = 0x137000;
const GPC_COEFF: u32 = 0x137004;
const GPC_SDM: u32 = 0x13700c;
const GPC_DETECTOR_SCALE: u32 = 0x137010;
const GPC_DETECTOR_CONTROL: u32 = 0x137014;
const GPC_UPDATE: u32 = 0x13701c;
const GPC_COMPLETION: u32 = 0x1328a0;
const UPDATE_SETUP: u32 = 1 << 22;
const UPDATE_TRIGGER: u32 = 1 << 31;
const UPDATE_DONE: u32 = 1 << 24;
const GPC_N: u32 = 36;
/// The entry coefficients (`0x137004`) seen and qualified on this board (#1183, #1201): latched
/// N 0x12 or 0x14, M = 8, P = 2, nothing else set.
const QUALIFIED_ENTRY_COEFF: [u32; 2] = [0x21208, 0x21408];
const DETECTOR_WRITE_ENABLE: u32 = 1 << 7;
const GPC_REF_SOURCE: u32 = 0x137120;
const GPC_REF_DIVIDER: u32 = 0x137140;
const GPC_SOURCE: u32 = 0x137160;
const GPC_DIVIDER: u32 = 0x1371d0;
const GPC_MUX_BIT: u32 = 1;

const MUX: u32 = 0x137100;
const HUBK07_PLL: u32 = 0x137040;
const HUBK07_REF_SOURCE: u32 = 0x137128;
const HUBK07_REF_DIVIDER: u32 = 0x137148;
const HUBK07_SOURCE: u32 = 0x137168;
const HUBK07_DIVIDER: u32 = 0x1371d8;
const HUBK07_MUX_BIT: u32 = 1 << 2;
const HUBK06_PLL: u32 = 0x1370e0;
const HUBK06_REF_SOURCE: u32 = 0x13713c;
const HUBK06_REF_DIVIDER: u32 = 0x13715c;
const HUBK06_SOURCE: u32 = 0x13717c;
const HUBK06_DIVIDER: u32 = 0x13726c;
const HUBK06_SOURCE_PLL: u32 = 1 << 8;
const HUBK06_SOURCE_DIVIDER: u32 = 1 << 30;
const HUB2CLK_SOURCE: u32 = 0x13_7180;
const HUB2CLK_DIVIDER: u32 = 0x13_7270;
const HUB2CLK_P8_DIVIDER: u32 = 0x8120_0303; // 648 MHz (SPPLL0 1620 MHz / 2.5)
const HUB2CLK_P0_DIVIDER: u32 = 0x8120_0301; // 1080 MHz (SPPLL0 1620 MHz / 1.5, Stock 580.178.04 P0 parity)
const SOURCE_PLL: u32 = 1 << 28;

const PLL_ENABLE: u32 = 1;
const PLL_SYNC: u32 = 1 << 2;
const PLL_DETECTOR: u32 = 1 << 5;
const PLL_LOCKED: u32 = 1 << 17;
const PLL_IDLE: u32 = 1 << 16;
const PLL_ACTIVE: u32 = PLL_ENABLE | PLL_SYNC | PLL_DETECTOR | PLL_LOCKED;
const PLL_LOCK_WAIT_US: u32 = 500;
const GPC_UPDATE_WAIT_US: u32 = 500;
const GPC_ENABLE_DELAY_US: u32 = 40;
const FALLBACK_DIVIDER: u32 = 0x81200202;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockError {
    UnsupportedBoard,
    Register { offset: u32, status: NvStatus },
    Readback { offset: u32, value: u32 },
    Timeout { offset: u32 },
}

#[derive(Debug, PartialEq, Eq)]
pub enum BoostError {
    Preflight(ClockError),
    Transition {
        cause: ClockError,
        recovery: Result<(), RestoreError>,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Stage {
    Voltage,
    Gpc,
    HubK07,
    HubK06,
}

/// Fallback state for one transition on the GPU that produced it.
#[must_use = "retain this state until the graphics clocks are restored"]
#[derive(Debug, PartialEq, Eq)]
pub struct SavedGraphicsClock {
    hubk06_source: u32,
    hubk06_divider: u32,
    /// Entry `0x137004` and `0x137010`: the latched N/P and detector scale the stock down
    /// path returns to.
    entry_coeff: u32,
    entry_scale: u32,
    /// Whether the down slide's coefficient update has been confirmed by its completion echo.
    /// `Unconfirmed` after a timeout: the coefficient register already holds the entry N, so a
    /// retry must see the echo (or re-run the update) before it leaves the PLL.
    slide: Slide,
    stage: Stage,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Slide {
    NotStarted,
    Unconfirmed,
    Confirmed,
}

#[derive(Debug, PartialEq, Eq)]
pub struct RestoreError {
    pub cause: ClockError,
    pub saved: SavedGraphicsClock,
}

fn read(io: &mut impl RegisterIo, offset: u32) -> Result<u32, ClockError> {
    let value = io
        .read32(offset)
        .map_err(|status| ClockError::Register { offset, status })?;
    if is_bus_error(value) {
        return Err(ClockError::Readback { offset, value });
    }
    Ok(value)
}

fn write(io: &mut impl RegisterIo, offset: u32, value: u32) -> Result<(), ClockError> {
    io.write32(offset, value)
        .map_err(|status| ClockError::Register { offset, status })
}

fn check(
    io: &mut impl RegisterIo,
    offset: u32,
    mask: u32,
    expected: u32,
) -> Result<(), ClockError> {
    let value = read(io, offset)?;
    if value & mask != expected {
        return Err(ClockError::Readback { offset, value });
    }
    Ok(())
}

fn poll(
    io: &mut impl RegisterIo,
    offset: u32,
    mask: u32,
    expected: u32,
    wait_us: u32,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    for _ in 0..wait_us {
        if read(io, offset)? & mask == expected {
            return Ok(());
        }
        delay_us(1);
    }
    check(io, offset, mask, expected).map_err(|error| match error {
        ClockError::Readback { value, .. } if !is_bus_error(value) => {
            ClockError::Timeout { offset }
        }
        other => other,
    })
}

fn change(io: &mut impl RegisterIo, offset: u32, mask: u32, bits: u32) -> Result<(), ClockError> {
    let old = read(io, offset)?;
    let new = (old & !mask) | bits;
    if old != new {
        write(io, offset, new)?;
    }
    Ok(())
}

fn set_voltage(
    io: &mut impl RegisterIo,
    duty: u32,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    check(io, PWM_PERIOD, u32::MAX, PERIOD)?;
    poll(io, PWM_DUTY, PWM_PENDING, 0, VOLTAGE_SETTLE_US, delay_us)?;
    if read(io, PWM_DUTY)? != duty {
        write(io, PWM_PERIOD, PERIOD)?;
        write(io, PWM_DUTY, PWM_PENDING | duty)?;
        poll(io, PWM_DUTY, u32::MAX, duty, VOLTAGE_SETTLE_US, delay_us)?;
        delay_us(VOLTAGE_SETTLE_US);
    }
    check(io, PWM_PERIOD, u32::MAX, PERIOD)
}

fn capture(
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
) -> Result<SavedGraphicsClock, ClockError> {
    if device_id != 0x1380 || subsystem_id != 0x3751_3842 {
        return Err(ClockError::UnsupportedBoard);
    }
    check(io, BOOT0, 0xfff0_0000, 0x1170_0000)?;
    // Admission (our policy; stock's transition accepts any latched N and P). Both paths run
    // the latched N at P = 1 with the GPC on the PLL at the raised voltage, and restore writes
    // the latched P back while the PLL is still selected; the other bits are carried into those
    // writes. Only the whole coefficients seen and qualified on this board are admitted. This
    // also refuses re-entry (N = the target), whose stale completion echo the update poll
    // could accept.
    let latched = read(io, GPC_COEFF)?;
    if !QUALIFIED_ENTRY_COEFF.contains(&latched) {
        return Err(ClockError::Readback {
            offset: GPC_COEFF,
            value: latched,
        });
    }
    for (offset, mask, value) in [
        (PWM_PERIOD, u32::MAX, PERIOD),
        (PWM_DUTY, u32::MAX, BOOT_DUTY),
        (MUX, GPC_MUX_BIT | HUBK07_MUX_BIT, 0),
        (GPC_PLL, u32::MAX, PLL_IDLE),
        // The stock transition (`_nv020801rm`) accepts any latched N and P, detector
        // scale, detector limits and SDM low byte: it rewrites or carries them. M is
        // carried into the final coefficient, so it must already be 8.
        (GPC_COEFF, 0xff, 0x08),
        (GPC_SDM, 0xffff_0000, 0x0200_0000),
        (GPC_DETECTOR_CONTROL, u32::MAX, 0xe600_1e00),
        (GPC_UPDATE, 0xffff_0000, 0x4100_0000),
        (GPC_REF_SOURCE, u32::MAX, 3),
        (GPC_REF_DIVIDER, u32::MAX, 0x8710_0606),
        (GPC_SOURCE, u32::MAX, 3),
        (GPC_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
        (HUBK07_PLL, u32::MAX, PLL_IDLE),
        (HUBK07_REF_SOURCE, u32::MAX, 3),
        (HUBK07_REF_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
        (HUBK07_SOURCE, u32::MAX, 0x2000_0003),
        (HUBK07_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
        (HUBK06_PLL, u32::MAX, PLL_IDLE),
        (HUBK06_REF_SOURCE, u32::MAX, 3),
        (HUBK06_REF_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
    ] {
        check(io, offset, mask, value)?;
    }
    let hubk06_source = read(io, HUBK06_SOURCE)?;
    let hubk06_divider = match hubk06_source {
        0x2000_0003 => FALLBACK_DIVIDER,
        0x6000_0003 => 0x8120_0002,
        value => {
            return Err(ClockError::Readback {
                offset: HUBK06_SOURCE,
                value,
            });
        }
    };
    check(io, HUBK06_DIVIDER, u32::MAX, hubk06_divider)?;
    // The restore target is the admitted coefficient: refuse if a later read disagrees.
    let entry_coeff = read(io, GPC_COEFF)?;
    if entry_coeff != latched {
        return Err(ClockError::Readback {
            offset: GPC_COEFF,
            value: entry_coeff,
        });
    }
    let entry_scale = read(io, GPC_DETECTOR_SCALE)?;
    Ok(SavedGraphicsClock {
        hubk06_source,
        hubk06_divider,
        entry_coeff,
        entry_scale,
        slide: Slide::NotStarted,
        stage: Stage::Voltage,
    })
}

fn set_detector_scale(io: &mut impl RegisterIo, scale: u32) -> Result<(), ClockError> {
    let control = read(io, GPC_DETECTOR_CONTROL)?;
    write(io, GPC_DETECTOR_CONTROL, control | DETECTOR_WRITE_ENABLE)?;
    let prior = read(io, GPC_DETECTOR_SCALE)?;
    write(io, GPC_DETECTOR_SCALE, (prior & !0x7f) | scale)?;
    write(io, GPC_DETECTOR_CONTROL, control)
}

fn enable_gpc(io: &mut impl RegisterIo, delay_us: &mut impl FnMut(u32)) -> Result<(), ClockError> {
    // The adaptive PLL starts from the latched N at P=2 (`_nv020801rm` writes P=2
    // whatever the latched P). The post-mux divider write changes P to 1 before the
    // N/SDM update.
    write(io, GPC_REF_DIVIDER, 0x8710_0606)?;
    write(io, GPC_REF_SOURCE, 3)?;
    let retained = read(io, GPC_COEFF)?;
    write(io, GPC_COEFF, (retained & !(0x3f << 16)) | (2 << 16))?;
    let limits = read(io, GPC_UPDATE)?;
    write(io, GPC_UPDATE, limits)?;

    // The first scale keeps the latched low seven bits under a fixed 0xe00.
    let scale = read(io, GPC_DETECTOR_SCALE)?;
    let detector = read(io, GPC_DETECTOR_CONTROL)?;
    write(io, GPC_DETECTOR_CONTROL, detector | DETECTOR_WRITE_ENABLE)?;
    write(io, GPC_DETECTOR_SCALE, 0xe00 | (scale & 0x7f))?;
    write(io, GPC_DETECTOR_CONTROL, detector)?;
    set_detector_scale(io, 25)?;
    write(io, GPC_DETECTOR_CONTROL, detector)?;

    write(io, GPC_PLL, PLL_IDLE | PLL_ENABLE)?;
    delay_us(GPC_ENABLE_DELAY_US);
    let control = PLL_IDLE | PLL_ENABLE | PLL_DETECTOR;
    write(io, GPC_PLL, control)?;
    write(io, GPC_PLL, control | PLL_SYNC)?;
    poll(
        io,
        GPC_PLL,
        PLL_ACTIVE,
        PLL_ACTIVE,
        PLL_LOCK_WAIT_US,
        delay_us,
    )?;
    change(io, MUX, GPC_MUX_BIT, GPC_MUX_BIT)?;
    check(io, MUX, GPC_MUX_BIT, GPC_MUX_BIT)?;
    change(io, GPC_SOURCE, SOURCE_PLL, SOURCE_PLL)?;
    write(io, GPC_COEFF, (retained & !(0x3f << 16)) | (1 << 16))?;
    set_detector_scale(io, 25)?;

    // Signed SDM +2048 is staged in the high byte and committed in the low
    // byte. The completion bit is independent of PLL lock.
    let sdm = read(io, GPC_SDM)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
    write(io, GPC_SDM, (sdm & !0xff00) | 0x0800)?;
    change(io, GPC_COEFF, 0xff00, GPC_N << 8)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP | UPDATE_TRIGGER)?;
    check(
        io,
        GPC_UPDATE,
        UPDATE_SETUP | UPDATE_TRIGGER,
        UPDATE_SETUP | UPDATE_TRIGGER,
    )?;
    delay_us(1);
    // The low byte echoes the applied N in the two stock captures. A
    // completion for the retained N must not be accepted for this update.
    poll(
        io,
        GPC_COMPLETION,
        UPDATE_DONE | 0xff,
        UPDATE_DONE | GPC_N,
        GPC_UPDATE_WAIT_US,
        delay_us,
    )?;
    write(io, GPC_SDM, (sdm & !0xffff) | 0x0808)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
    write(io, GPC_UPDATE, limits)
}

fn enable_hub_pll(
    io: &mut impl RegisterIo,
    control: u32,
    ref_source: u32,
    ref_divider: u32,
    coeff: u32,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    write(io, ref_divider, FALLBACK_DIVIDER)?;
    write(io, ref_source, 3)?;
    write(io, control + 4, coeff)?;
    write(io, control, PLL_IDLE | PLL_ENABLE)?;
    poll(
        io,
        control,
        PLL_LOCKED,
        PLL_LOCKED,
        PLL_LOCK_WAIT_US,
        delay_us,
    )?;
    write(io, control, PLL_IDLE | PLL_ENABLE | PLL_SYNC)?;
    check(io, control, PLL_ACTIVE, PLL_ENABLE | PLL_SYNC | PLL_LOCKED)
}

fn boost(
    io: &mut impl RegisterIo,
    saved: &mut SavedGraphicsClock,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    set_voltage(io, BOOST_DUTY, delay_us)?;

    saved.stage = Stage::Gpc;
    enable_gpc(io, delay_us)?;

    saved.stage = Stage::HubK07;
    enable_hub_pll(
        io,
        HUBK07_PLL,
        HUBK07_REF_SOURCE,
        HUBK07_REF_DIVIDER,
        0x12c13,
        delay_us,
    )?;
    change(io, MUX, HUBK07_MUX_BIT, HUBK07_MUX_BIT)?;
    check(io, MUX, HUBK07_MUX_BIT, HUBK07_MUX_BIT)?;
    change(io, HUBK07_SOURCE, SOURCE_PLL, SOURCE_PLL)?;

    saved.stage = Stage::HubK06;
    enable_hub_pll(
        io,
        HUBK06_PLL,
        HUBK06_REF_SOURCE,
        HUBK06_REF_DIVIDER,
        0x1220f,
        delay_us,
    )?;
    change(io, HUBK06_DIVIDER, 0x3f00, 0)?;
    change(
        io,
        HUBK06_SOURCE,
        HUBK06_SOURCE_DIVIDER,
        HUBK06_SOURCE_DIVIDER,
    )?;
    change(io, HUBK06_SOURCE, HUBK06_SOURCE_PLL, HUBK06_SOURCE_PLL)?;

    for (offset, mask, value) in [
        (GPC_COEFF, u32::MAX, 0x12408),
        (GPC_UPDATE, UPDATE_SETUP | UPDATE_TRIGGER, 0),
        (GPC_SDM, u32::MAX, 0x0200_0808),
        (GPC_PLL, PLL_ACTIVE, PLL_ACTIVE),
        (GPC_SOURCE, u32::MAX, 0x1000_0003),
        (HUBK07_PLL, PLL_ACTIVE, PLL_ENABLE | PLL_SYNC | PLL_LOCKED),
        (HUBK07_PLL + 4, u32::MAX, 0x12c13),
        (HUBK07_SOURCE, u32::MAX, 0x3000_0003),
        (HUBK06_PLL, PLL_ACTIVE, PLL_ENABLE | PLL_SYNC | PLL_LOCKED),
        (HUBK06_PLL + 4, u32::MAX, 0x1220f),
        (HUBK06_DIVIDER, u32::MAX, 0x8120_0002),
        (HUBK06_SOURCE, u32::MAX, 0x6000_0103),
        (
            MUX,
            GPC_MUX_BIT | HUBK07_MUX_BIT,
            GPC_MUX_BIT | HUBK07_MUX_BIT,
        ),
        (PWM_DUTY, u32::MAX, BOOST_DUTY),
    ] {
        check(io, offset, mask, value)?;
    }
    Ok(())
}

fn disable_pll(
    io: &mut impl RegisterIo,
    offset: u32,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    let control = read(io, offset)?;
    if control & PLL_ACTIVE != 0 {
        change(io, offset, PLL_SYNC, 0)?;
        change(io, offset, PLL_ENABLE, 0)?;
        change(io, offset, PLL_DETECTOR, 0)?;
    }
    poll(io, offset, PLL_ACTIVE, 0, PLL_LOCK_WAIT_US, delay_us)
}

/// Selects the board's first graphics PLL point from its initial state.
/// Pass the subsystem device in bits 31:16 and subsystem vendor in bits 15:0.
/// The recovery result reports whether the fallback routes, GPC cleanup,
/// and restored PWM setting were confirmed after a transition failure.
/// Failed recovery returns the state needed to retry restore on the same GPU.
pub fn boost_gm107_p0(
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
    mut delay_us: impl FnMut(u32),
) -> Result<SavedGraphicsClock, BoostError> {
    let mut saved = capture(io, device_id, subsystem_id).map_err(BoostError::Preflight)?;
    if let Err(cause) = boost(io, &mut saved, &mut delay_us) {
        let recovery = restore_gm107_p0(io, saved, &mut delay_us);
        return Err(BoostError::Transition { cause, recovery });
    }
    Ok(saved)
}

/// Confirms the pre-boost routes and GPC cleanup before restoring the
/// voltage. An error before these checks pass leaves the last commanded
/// voltage in effect.
/// Restore consumes the saved state on success and returns it on error.
/// Use it only with the GPU and uninterrupted ownership that produced it.
/// The inactive PLL coefficients retain their programmed values.
pub fn restore_gm107_p0(
    io: &mut impl RegisterIo,
    mut saved: SavedGraphicsClock,
    mut delay_us: impl FnMut(u32),
) -> Result<(), RestoreError> {
    restore_routes_and_voltage(io, &mut saved, &mut delay_us)
        .map_err(|cause| RestoreError { cause, saved })
}

/// The stock down path (`offline_fallback_retune`, both QEMU captures): while the GPC PLL is
/// still selected, a completion-checked update slides N back to the entry's latched N, the
/// detector scale goes to `0xe00 | (entry & 0x7f)` (as on the way up; both captures write
/// `0xe19` from an `0xe19` entry) and P goes back to 2. The PLL leaves in its entry state,
/// so the completion echo is the latched N again and the next boost cannot see a stale echo of
/// the target. A missing completion stops here, still on the PLL, as stock does (`0x65`).
fn slide_gpc_to_entry(
    io: &mut impl RegisterIo,
    saved: &mut SavedGraphicsClock,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    if saved.slide == Slide::Confirmed {
        return Ok(());
    }
    let selected = read(io, MUX)? & GPC_MUX_BIT != 0;
    let active = read(io, GPC_PLL)? & PLL_ACTIVE == PLL_ACTIVE;
    if !selected || !active {
        // Nothing to slide: the GPC already left the PLL.
        saved.slide = Slide::Confirmed;
        return Ok(());
    }
    let entry_n = (saved.entry_coeff >> 8) & 0xff;
    let coeff = read(io, GPC_COEFF)?;
    let echoed = |value: u32| value & (UPDATE_DONE | 0xff) == UPDATE_DONE | entry_n;
    // A retry after a timeout counts the slide only if the echo now shows the entry N.
    let late = saved.slide == Slide::Unconfirmed && echoed(read(io, GPC_COMPLETION)?);
    let mut result = Ok(());
    if !late && ((coeff >> 8) & 0xff != entry_n || saved.slide == Slide::Unconfirmed) {
        let limits = read(io, GPC_UPDATE)? & !(UPDATE_SETUP | UPDATE_TRIGGER);
        let sdm = read(io, GPC_SDM)?;
        // From the first write on, the slide may be under way even if a write reports an
        // error (it may still have reached the device): a retry must see the echo or repeat
        // the update.
        saved.slide = Slide::Unconfirmed;
        write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
        write(io, GPC_SDM, sdm & !0xff00)?;
        write(io, GPC_COEFF, (coeff & !0xff00) | (entry_n << 8))?;
        write(io, GPC_UPDATE, limits | UPDATE_SETUP | UPDATE_TRIGGER)?;
        delay_us(1);
        result = poll(
            io,
            GPC_COMPLETION,
            UPDATE_DONE | 0xff,
            UPDATE_DONE | entry_n,
            GPC_UPDATE_WAIT_US,
            delay_us,
        );
        // Stock clears the update and restores the detector even when the completion
        // expires (`native_expired`); only the P = 2 write is skipped.
        write(io, GPC_SDM, sdm & !0xffff)?;
        write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
        write(io, GPC_UPDATE, limits)?;
    } else if late {
        // An earlier attempt may have stopped after its update and before its SDM cleanup
        // completed. Finish it without a second update; nothing changes if it completed. The
        // route restore clears and checks the update bits.
        change(io, GPC_SDM, 0xffff, 0)?;
    }
    let detector = read(io, GPC_DETECTOR_CONTROL)? & !DETECTOR_WRITE_ENABLE;
    write(io, GPC_DETECTOR_CONTROL, detector | DETECTOR_WRITE_ENABLE)?;
    write(io, GPC_DETECTOR_SCALE, 0xe00 | (saved.entry_scale & 0x7f))?;
    write(io, GPC_DETECTOR_CONTROL, detector)?;
    result?;
    let coeff = read(io, GPC_COEFF)?;
    write(
        io,
        GPC_COEFF,
        (coeff & !(0x3f << 16)) | (saved.entry_coeff & (0x3f << 16)),
    )?;
    // A write can be acknowledged and never reach the device. Read back what the slide wrote and
    // the completion poll does not cover before the retry state is released. A mismatch leaves
    // the slide unconfirmed; a retry repeats the SDM cleanup, the detector and P writes through
    // the late-completion path.
    check(io, GPC_SDM, 0xffff, 0)?;
    check(
        io,
        GPC_DETECTOR_SCALE,
        u32::MAX,
        0xe00 | (saved.entry_scale & 0x7f),
    )?;
    check(io, GPC_COEFF, u32::MAX, saved.entry_coeff)?;
    // Confirmed only once P is back and verified: a retry after a failed read or write here
    // repeats the detector and P writes through the late-completion path.
    saved.slide = Slide::Confirmed;
    Ok(())
}

fn restore_routes_and_voltage(
    io: &mut impl RegisterIo,
    saved: &mut SavedGraphicsClock,
    mut delay_us: impl FnMut(u32),
) -> Result<(), ClockError> {
    if saved.stage >= Stage::HubK06 {
        change(io, HUBK06_SOURCE, HUBK06_SOURCE_PLL, 0)?;
        change(io, HUBK06_DIVIDER, 0x3f00, saved.hubk06_divider & 0x3f00)?;
        change(
            io,
            HUBK06_SOURCE,
            HUBK06_SOURCE_DIVIDER,
            saved.hubk06_source & HUBK06_SOURCE_DIVIDER,
        )?;
        check(io, HUBK06_SOURCE, u32::MAX, saved.hubk06_source)?;
        check(io, HUBK06_DIVIDER, u32::MAX, saved.hubk06_divider)?;
        disable_pll(io, HUBK06_PLL, &mut delay_us)?;
    }
    if saved.stage >= Stage::HubK07 {
        change(io, HUBK07_SOURCE, SOURCE_PLL, 0)?;
        change(io, MUX, HUBK07_MUX_BIT, 0)?;
        check(io, MUX, HUBK07_MUX_BIT, 0)?;
        check(io, HUBK07_SOURCE, u32::MAX, 0x2000_0003)?;
        check(io, HUBK07_DIVIDER, u32::MAX, FALLBACK_DIVIDER)?;
        disable_pll(io, HUBK07_PLL, &mut delay_us)?;
    }
    if saved.stage >= Stage::Gpc {
        // Only a completed GPC transition (later stages reached) slides back like stock's down
        // path; a transition that failed inside the GPC stage takes stock's plain recovery
        // (route, mux, disable), as the replay's `native_no_completion` case does.
        if saved.stage > Stage::Gpc {
            slide_gpc_to_entry(io, saved, &mut delay_us)?;
        }
        change(io, GPC_SOURCE, SOURCE_PLL, 0)?;
        change(io, MUX, GPC_MUX_BIT, 0)?;
        check(io, MUX, GPC_MUX_BIT, 0)?;
        check(io, GPC_SOURCE, u32::MAX, 3)?;
        check(io, GPC_DIVIDER, u32::MAX, FALLBACK_DIVIDER)?;
        change(io, GPC_UPDATE, UPDATE_TRIGGER | UPDATE_SETUP, 0)?;
        change(io, GPC_DETECTOR_CONTROL, DETECTOR_WRITE_ENABLE, 0)?;
        check(io, GPC_UPDATE, UPDATE_TRIGGER | UPDATE_SETUP, 0)?;
        check(io, GPC_DETECTOR_CONTROL, DETECTOR_WRITE_ENABLE, 0)?;
        disable_pll(io, GPC_PLL, &mut delay_us)?;
    }
    check(io, MUX, GPC_MUX_BIT | HUBK07_MUX_BIT, 0)?;
    check(io, GPC_SOURCE, u32::MAX, 3)?;
    check(io, GPC_DIVIDER, u32::MAX, FALLBACK_DIVIDER)?;
    check(io, HUBK07_SOURCE, u32::MAX, 0x2000_0003)?;
    check(io, HUBK07_DIVIDER, u32::MAX, FALLBACK_DIVIDER)?;
    check(io, HUBK06_SOURCE, u32::MAX, saved.hubk06_source)?;
    check(io, HUBK06_DIVIDER, u32::MAX, saved.hubk06_divider)?;
    set_voltage(io, BOOT_DUTY, &mut delay_us)
}

/// PCI device ID for the Quadro K2200 (`GM107GL`).
pub const K2200_PCI_DEVICE: u16 = 0x13ba;
/// PCI subsystem ID for the NVIDIA Quadro K2200 (`10de:1097`), packed as
/// `(subsystem_device << 16) | subsystem_vendor` to match `boost_gm107_p0`.
pub const K2200_SUBSYSTEM_ID: u32 = 0x1097_10de;
/// Quadro K2200 VBIOS `82.07.A4.00.01` `VOLT v50` PWM period = 96:
/// `V(duty) = 600.0 mV + duty * 6.25 mV`.
const K2200_MIN_ENTRY_DUTY: u32 = 0x34; // 925.0 mV (admits high-ASIC K2200s observed down to 0x36 / 937.5 mV)
/// Stock Quadro K2200 P0 operating point:
/// - `[O]` Observed on physical Quadro K2200 (`10de:13ba`, `10de:1097`), VBIOS `82.07.A4.00.01`
/// - `[O]` GPC `N = 44` (`~1126.4 MHz`, stock boost `1124 MHz`), PWM duty `0x55` (`1131.2 mV`),
///   XBAR (`HUBK07`) coeff `0x0001_4a1d` (`1026 MHz`), SYS (`HUBK06`) coeff `0x0001_481f` (`1026 MHz`).
/// - No proprietary NVIDIA source or machine code is copied.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct K2200ClockPoint {
    pub pwm_duty: u32,
    pub gpc_n: u32,
    pub gpc_sdm: u8,
    pub xbar_coeff: u32,
    pub sys_coeff: u32,
}

impl K2200ClockPoint {
    /// Verified stock-spec P0 operating point for Quadro K2200 (`10de:13ba`, `10de:1097`).
    pub const STOCK_P0: Self = Self {
        pwm_duty: 0x55,
        gpc_n: 44,
        gpc_sdm: 0x00,
        xbar_coeff: 0x0001_4a1d,
        sys_coeff: 0x0001_481f,
    };
}

/// Saved Quadro K2200 clock/voltage state to restore cleanly on teardown.
#[derive(Debug, PartialEq, Eq)]
pub struct SavedK2200Clock {
    inner: SavedGraphicsClock,
    entry_duty: u32,
    hub2clk_entry_divider: Option<u32>,
    hub2clk_boosted: bool,
}

impl SavedK2200Clock {
    /// PWM duty captured before raising voltage (restored after PLL fallback).
    pub const fn entry_duty(&self) -> u32 {
        self.entry_duty
    }
}

/// Error returned by [`boost_gm107_k2200_p0`].
#[derive(Debug, PartialEq, Eq)]
pub enum K2200BoostError {
    /// Validation failed before any register write; hardware is untouched.
    Preflight(ClockError),
    /// A write or poll failed mid-transition; `recovery` carries the rollback result.
    Transition {
        cause: ClockError,
        recovery: Result<(), K2200RestoreError>,
    },
}

/// Error returned by [`restore_gm107_k2200_p0`], preserving `saved` (including `entry_duty`)
/// so callers can retry recovery without losing the captured baseline voltage.
#[derive(Debug, PartialEq, Eq)]
pub struct K2200RestoreError {
    pub cause: ClockError,
    pub saved: SavedK2200Clock,
}

fn enable_k2200_gpc(
    io: &mut impl RegisterIo,
    gpc_n: u32,
    gpc_sdm: u8,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    write(io, GPC_REF_DIVIDER, 0x8710_0606)?;
    write(io, GPC_REF_SOURCE, 3)?;
    let retained = read(io, GPC_COEFF)?;
    write(io, GPC_COEFF, (retained & !(0x3f << 16)) | (2 << 16))?;
    let limits = read(io, GPC_UPDATE)?;
    write(io, GPC_UPDATE, limits)?;

    let scale = read(io, GPC_DETECTOR_SCALE)?;
    let detector = read(io, GPC_DETECTOR_CONTROL)?;
    write(io, GPC_DETECTOR_CONTROL, detector | DETECTOR_WRITE_ENABLE)?;
    write(io, GPC_DETECTOR_SCALE, 0xe00 | (scale & 0x7f))?;
    write(io, GPC_DETECTOR_CONTROL, detector)?;
    set_detector_scale(io, 25)?;
    write(io, GPC_DETECTOR_CONTROL, detector)?;

    write(io, GPC_PLL, PLL_IDLE | PLL_ENABLE)?;
    delay_us(GPC_ENABLE_DELAY_US);
    let control = PLL_IDLE | PLL_ENABLE | PLL_DETECTOR;
    write(io, GPC_PLL, control)?;
    write(io, GPC_PLL, control | PLL_SYNC)?;
    poll(
        io,
        GPC_PLL,
        PLL_ACTIVE,
        PLL_ACTIVE,
        PLL_LOCK_WAIT_US,
        delay_us,
    )?;
    change(io, MUX, GPC_MUX_BIT, GPC_MUX_BIT)?;
    check(io, MUX, GPC_MUX_BIT, GPC_MUX_BIT)?;
    change(io, GPC_SOURCE, SOURCE_PLL, SOURCE_PLL)?;
    write(io, GPC_COEFF, (retained & !(0x3f << 16)) | (1 << 16))?;
    set_detector_scale(io, 25)?;

    let sdm = read(io, GPC_SDM)?;
    let sdm_byte = u32::from(gpc_sdm);
    write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
    write(io, GPC_SDM, (sdm & !0xff00) | (sdm_byte << 8))?;
    change(io, GPC_COEFF, 0xff00, gpc_n << 8)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP | UPDATE_TRIGGER)?;
    check(
        io,
        GPC_UPDATE,
        UPDATE_SETUP | UPDATE_TRIGGER,
        UPDATE_SETUP | UPDATE_TRIGGER,
    )?;
    delay_us(1);
    poll(
        io,
        GPC_COMPLETION,
        UPDATE_DONE | 0xff,
        UPDATE_DONE | gpc_n,
        GPC_UPDATE_WAIT_US,
        delay_us,
    )?;
    write(io, GPC_SDM, (sdm & !0xffff) | (sdm_byte << 8) | sdm_byte)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
    write(io, GPC_UPDATE, limits)
}

/// Raises a Quadro K2200 (`10de:13ba`, `10de:1097`) from its idle P8 bypass state to the
/// verified Stock-P0 core/XBAR/SYS PLL operating point (`K2200ClockPoint::STOCK_P0`).
///
/// The caller must hold exclusive clock, voltage, and BAR0 register access from boost
/// through [`restore_gm107_k2200_p0`].
#[inline(never)]
pub fn boost_gm107_k2200_p0(
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
    mut delay_us: impl FnMut(u32),
) -> Result<SavedK2200Clock, K2200BoostError> {
    if device_id != K2200_PCI_DEVICE || subsystem_id != K2200_SUBSYSTEM_ID {
        return Err(K2200BoostError::Preflight(ClockError::UnsupportedBoard));
    }
    let target = K2200ClockPoint::STOCK_P0;
    let preflight = (|| -> Result<SavedK2200Clock, ClockError> {
        check(io, BOOT0, 0xfff0_0000, 0x1170_0000)?;
        let entry_coeff = read(io, GPC_COEFF)?;
        if (entry_coeff & 0xff) != 8 || ((entry_coeff >> 16) & 0x3f) != 2 {
            return Err(ClockError::Readback {
                offset: GPC_COEFF,
                value: entry_coeff,
            });
        }
        let entry_duty = read(io, PWM_DUTY)?;
        // Never accept an idle duty above the target P0 duty (would lower voltage before enabling PLLs).
        let max_entry_duty = target.pwm_duty.min(K2200_MAX_DUTY);
        if !(K2200_MIN_ENTRY_DUTY..=max_entry_duty).contains(&entry_duty) {
            return Err(ClockError::Readback {
                offset: PWM_DUTY,
                value: entry_duty,
            });
        }
        for (offset, mask, value) in [
            (PWM_PERIOD, u32::MAX, PERIOD),
            (MUX, GPC_MUX_BIT | HUBK07_MUX_BIT, 0),
            (GPC_PLL, u32::MAX, PLL_IDLE),
            (GPC_SDM, 0xffff_0000, 0x0200_0000),
            (GPC_DETECTOR_CONTROL, u32::MAX, 0xe600_1e00),
            (GPC_UPDATE, 0xffff_0000, 0x4100_0000),
            (GPC_REF_SOURCE, u32::MAX, 3),
            (GPC_REF_DIVIDER, u32::MAX, 0x8710_0606),
            (GPC_SOURCE, u32::MAX, 3),
            (GPC_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
            (HUBK07_PLL, u32::MAX, PLL_IDLE),
            (HUBK07_REF_SOURCE, u32::MAX, 3),
            (HUBK07_REF_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
            (HUBK07_SOURCE, u32::MAX, 0x2000_0003),
            (HUBK07_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
            (HUBK06_PLL, u32::MAX, PLL_IDLE),
            (HUBK06_REF_SOURCE, u32::MAX, 3),
            (HUBK06_REF_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
        ] {
            check(io, offset, mask, value)?;
        }
        let hubk06_source = read(io, HUBK06_SOURCE)?;
        let hubk06_divider = match hubk06_source {
            0x2000_0003 => FALLBACK_DIVIDER,
            0x6000_0003 => 0x8120_0002,
            value => {
                return Err(ClockError::Readback {
                    offset: HUBK06_SOURCE,
                    value,
                });
            }
        };
        check(io, HUBK06_DIVIDER, u32::MAX, hubk06_divider)?;
        let entry_scale = read(io, GPC_DETECTOR_SCALE)?;
        let hub2clk_entry_divider = match (io.read32(HUB2CLK_SOURCE), io.read32(HUB2CLK_DIVIDER)) {
            (Ok(3), Ok(HUB2CLK_P8_DIVIDER)) => Some(HUB2CLK_P8_DIVIDER),
            _ => None,
        };
        Ok(SavedK2200Clock {
            inner: SavedGraphicsClock {
                hubk06_source,
                hubk06_divider,
                entry_coeff,
                entry_scale,
                slide: Slide::NotStarted,
                stage: Stage::Voltage,
            },
            entry_duty,
            hub2clk_entry_divider,
            hub2clk_boosted: false,
        })
    })();
    let mut saved = preflight.map_err(K2200BoostError::Preflight)?;
    let run = (|| -> Result<(), ClockError> {
        set_voltage(io, target.pwm_duty, &mut delay_us)?;
        saved.inner.stage = Stage::Gpc;
        enable_k2200_gpc(io, target.gpc_n, target.gpc_sdm, &mut delay_us)?;
        saved.inner.stage = Stage::HubK07;
        enable_hub_pll(
            io,
            HUBK07_PLL,
            HUBK07_REF_SOURCE,
            HUBK07_REF_DIVIDER,
            target.xbar_coeff,
            &mut delay_us,
        )?;
        change(io, MUX, HUBK07_MUX_BIT, HUBK07_MUX_BIT)?;
        check(io, MUX, HUBK07_MUX_BIT, HUBK07_MUX_BIT)?;
        change(io, HUBK07_SOURCE, SOURCE_PLL, SOURCE_PLL)?;
        saved.inner.stage = Stage::HubK06;
        enable_hub_pll(
            io,
            HUBK06_PLL,
            HUBK06_REF_SOURCE,
            HUBK06_REF_DIVIDER,
            target.sys_coeff,
            &mut delay_us,
        )?;
        change(io, HUBK06_DIVIDER, 0x3f00, 0)?;
        change(
            io,
            HUBK06_SOURCE,
            HUBK06_SOURCE_DIVIDER,
            HUBK06_SOURCE_DIVIDER,
        )?;
        change(io, HUBK06_SOURCE, HUBK06_SOURCE_PLL, HUBK06_SOURCE_PLL)?;
        if saved.hub2clk_entry_divider.is_some() {
            write(io, HUB2CLK_DIVIDER, HUB2CLK_P0_DIVIDER)?;
            saved.hub2clk_boosted = true;
            check(io, HUB2CLK_DIVIDER, u32::MAX, HUB2CLK_P0_DIVIDER)?;
        }
        verify_k2200_post_boost(
            io,
            saved.inner.entry_coeff,
            target.gpc_n,
            target.gpc_sdm,
            target.xbar_coeff,
            target.sys_coeff,
            target.pwm_duty,
        )
    })();
    if let Err(cause) = run {
        let recovery = restore_gm107_k2200_p0(io, saved, &mut delay_us);
        return Err(K2200BoostError::Transition { cause, recovery });
    }
    Ok(saved)
}

#[allow(clippy::too_many_arguments)]
fn verify_k2200_post_boost(
    io: &mut impl RegisterIo,
    entry_coeff: u32,
    gpc_n: u32,
    gpc_sdm: u8,
    xbar_coeff: u32,
    sys_coeff: u32,
    pwm_duty: u32,
) -> Result<(), ClockError> {
    let expected_gpc_coeff = (entry_coeff & !((0x3f << 16) | 0xff00)) | (1 << 16) | (gpc_n << 8);
    let sdm_byte = u32::from(gpc_sdm);
    let expected_sdm = 0x0200_0000 | (sdm_byte << 8) | sdm_byte;
    for (offset, mask, value) in [
        (GPC_COEFF, u32::MAX, expected_gpc_coeff),
        (GPC_UPDATE, UPDATE_SETUP | UPDATE_TRIGGER, 0),
        (GPC_SDM, u32::MAX, expected_sdm),
        (GPC_PLL, PLL_ACTIVE, PLL_ACTIVE),
        (GPC_SOURCE, u32::MAX, 0x1000_0003),
        (HUBK07_PLL, PLL_ACTIVE, PLL_ENABLE | PLL_SYNC | PLL_LOCKED),
        (HUBK07_PLL + 4, u32::MAX, xbar_coeff),
        (HUBK07_SOURCE, u32::MAX, 0x3000_0003),
        (HUBK06_PLL, PLL_ACTIVE, PLL_ENABLE | PLL_SYNC | PLL_LOCKED),
        (HUBK06_PLL + 4, u32::MAX, sys_coeff),
        (HUBK06_DIVIDER, u32::MAX, 0x8120_0002),
        (HUBK06_SOURCE, u32::MAX, 0x6000_0103),
        (
            MUX,
            GPC_MUX_BIT | HUBK07_MUX_BIT,
            GPC_MUX_BIT | HUBK07_MUX_BIT,
        ),
        (PWM_DUTY, u32::MAX, pwm_duty),
    ] {
        check(io, offset, mask, value)?;
    }
    Ok(())
}

/// Restores Quadro K2200 fallback routes, disables PLLs, and restores the captured idle
/// PWM duty strictly *after* all clock domains are confirmed back on bypass.
#[inline(never)]
pub fn restore_gm107_k2200_p0(
    io: &mut impl RegisterIo,
    mut saved: SavedK2200Clock,
    mut delay_us: impl FnMut(u32),
) -> Result<(), K2200RestoreError> {
    let inner_res = (|| -> Result<(), ClockError> {
        if saved.hub2clk_boosted {
            if let Some(entry_div) = saved.hub2clk_entry_divider {
                write(io, HUB2CLK_DIVIDER, entry_div)?;
                check(io, HUB2CLK_DIVIDER, u32::MAX, entry_div)?;
            }
            saved.hub2clk_boosted = false;
        }
        if saved.inner.stage >= Stage::HubK06 {
            change(io, HUBK06_SOURCE, HUBK06_SOURCE_PLL, 0)?;
            change(
                io,
                HUBK06_DIVIDER,
                0x3f00,
                saved.inner.hubk06_divider & 0x3f00,
            )?;
            change(
                io,
                HUBK06_SOURCE,
                HUBK06_SOURCE_DIVIDER,
                saved.inner.hubk06_source & HUBK06_SOURCE_DIVIDER,
            )?;
            check(io, HUBK06_SOURCE, u32::MAX, saved.inner.hubk06_source)?;
            check(io, HUBK06_DIVIDER, u32::MAX, saved.inner.hubk06_divider)?;
            disable_pll(io, HUBK06_PLL, &mut delay_us)?;
        }
        if saved.inner.stage >= Stage::HubK07 {
            change(io, HUBK07_SOURCE, SOURCE_PLL, 0)?;
            change(io, MUX, HUBK07_MUX_BIT, 0)?;
            check(io, MUX, HUBK07_MUX_BIT, 0)?;
            check(io, HUBK07_SOURCE, u32::MAX, 0x2000_0003)?;
            check(io, HUBK07_DIVIDER, u32::MAX, FALLBACK_DIVIDER)?;
            disable_pll(io, HUBK07_PLL, &mut delay_us)?;
        }
        if saved.inner.stage >= Stage::Gpc {
            if saved.inner.stage > Stage::Gpc {
                slide_gpc_to_entry(io, &mut saved.inner, &mut delay_us)?;
            }
            change(io, GPC_SOURCE, SOURCE_PLL, 0)?;
            change(io, MUX, GPC_MUX_BIT, 0)?;
            check(io, MUX, GPC_MUX_BIT, 0)?;
            check(io, GPC_SOURCE, u32::MAX, 3)?;
            check(io, GPC_DIVIDER, u32::MAX, FALLBACK_DIVIDER)?;
            change(io, GPC_UPDATE, UPDATE_TRIGGER | UPDATE_SETUP, 0)?;
            change(io, GPC_DETECTOR_CONTROL, DETECTOR_WRITE_ENABLE, 0)?;
            check(io, GPC_UPDATE, UPDATE_TRIGGER | UPDATE_SETUP, 0)?;
            check(io, GPC_DETECTOR_CONTROL, DETECTOR_WRITE_ENABLE, 0)?;
            disable_pll(io, GPC_PLL, &mut delay_us)?;
        }
        set_voltage(io, saved.entry_duty, &mut delay_us)
    })();
    inner_res.map_err(|cause| K2200RestoreError { cause, saved })
}

/// `GPC2CLK` bypass LDIV value yielding 135 MHz 1x from 1620 MHz SPPLL0 (`1620 * 2 / 12 / 2`).
pub const K2200_DEEP_IDLE_GPC_DIVIDER: u32 = 0x8120_0a0a;
/// Minimum safe undervolt idle PWM duty (`0x20` = 800.0 mV on K2200 VBIOS `VOLT v50`, +200 mV above `min_uv` = 600 mV).
pub const K2200_MIN_IDLE_DUTY: u32 = 0x20;
/// Maximum allowed PWM duty (`0x60` = 1200.0 mV, exact K2200 VBIOS `VOLT v50` `max_uv`).
pub const K2200_MAX_DUTY: u32 = 0x60;

/// Alias for K2200 operating points used by the dynamic P8/P0 idle governor.
pub type Gm107BoardTarget = K2200ClockPoint;

impl Gm107BoardTarget {
    /// Alias matching the governor's Stock-P0 naming.
    pub const K2200_STOCK_P0: Self = Self::STOCK_P0;
}

/// On-die thermal throttling tier for Maxwell (`GM107`) dynamic GPC control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gm107ThermalTier {
    Full,
    Warm,
    Hot,
}

/// Hysteresis-guarded thermal controller for GM107 P0 GPC clocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gm107ThermalGuard {
    tier: Gm107ThermalTier,
}

impl Default for Gm107ThermalGuard {
    fn default() -> Self {
        Self::new()
    }
}

impl Gm107ThermalGuard {
    pub const WARM_ENTER_C: i32 = 75;
    pub const WARM_EXIT_C: i32 = 70;
    pub const HOT_ENTER_C: i32 = 82;
    pub const HOT_EXIT_C: i32 = 76;

    pub const fn new() -> Self {
        Self {
            tier: Gm107ThermalTier::Full,
        }
    }

    pub const fn tier(&self) -> Gm107ThermalTier {
        self.tier
    }

    pub const fn is_throttled(&self) -> bool {
        !matches!(self.tier, Gm107ThermalTier::Full)
    }

    pub fn update(&mut self, temp_c: i32) -> Gm107ThermalTier {
        self.tier = match self.tier {
            Gm107ThermalTier::Full => {
                if temp_c >= Self::HOT_ENTER_C {
                    Gm107ThermalTier::Hot
                } else if temp_c >= Self::WARM_ENTER_C {
                    Gm107ThermalTier::Warm
                } else {
                    Gm107ThermalTier::Full
                }
            }
            Gm107ThermalTier::Warm => {
                if temp_c >= Self::HOT_ENTER_C {
                    Gm107ThermalTier::Hot
                } else if temp_c <= Self::WARM_EXIT_C {
                    Gm107ThermalTier::Full
                } else {
                    Gm107ThermalTier::Warm
                }
            }
            Gm107ThermalTier::Hot => {
                if temp_c <= Self::WARM_EXIT_C {
                    Gm107ThermalTier::Full
                } else if temp_c <= Self::HOT_EXIT_C {
                    Gm107ThermalTier::Warm
                } else {
                    Gm107ThermalTier::Hot
                }
            }
        };
        self.tier
    }

    pub fn target_gpc_n(&self, base_gpc_n: u32) -> u32 {
        match self.tier {
            Gm107ThermalTier::Full => base_gpc_n,
            Gm107ThermalTier::Warm => base_gpc_n.saturating_sub(4).max(36).min(base_gpc_n),
            Gm107ThermalTier::Hot => 36.min(base_gpc_n),
        }
    }
}

/// One coupled `(gpc_n, gpc_sdm, pwm_duty)` V/F operating point for a K2200.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gm107VfPoint {
    pub gpc_n: u32,
    pub gpc_sdm: u8,
    pub pwm_duty: u32,
}

/// Per-card 3-tier thermal V/F curve plus MCLK/timing/deep-idle profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gm107VfCurve {
    pub full: Gm107VfPoint,
    pub warm: Gm107VfPoint,
    pub hot: Gm107VfPoint,
    pub dram_n2: u8,
    pub xbar_n: u32,
    pub sys_n: u32,
    pub gddr5_profile: u8,
    pub idle_duty: u32,
    pub idle_135mhz: bool,
}

/// Hysteresis-guarded software power limit controller for GM107 K2200 cards.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gm107PowerGuard {
    limit_mw: u32,
    drop_steps: u32,
    headroom_ticks: u32,
}

impl Gm107PowerGuard {
    pub const fn new(limit_mw: u32) -> Self {
        Self {
            limit_mw,
            drop_steps: 0,
            headroom_ticks: 0,
        }
    }

    pub const fn limit_mw(&self) -> u32 {
        self.limit_mw
    }

    pub const fn is_throttled(&self) -> bool {
        self.drop_steps > 0
    }

    pub fn set_limit_mw(&mut self, limit_mw: u32) {
        if self.limit_mw != limit_mw {
            self.limit_mw = limit_mw;
            if limit_mw == 0 {
                self.drop_steps = 0;
                self.headroom_ticks = 0;
            }
        }
    }

    pub fn reset(&mut self) {
        self.drop_steps = 0;
        self.headroom_ticks = 0;
    }

    pub fn update(&mut self, power_mw: u32) {
        if self.limit_mw == 0 {
            self.drop_steps = 0;
            self.headroom_ticks = 0;
            return;
        }
        if power_mw > self.limit_mw {
            self.drop_steps = (self.drop_steps + 1).min(12);
            self.headroom_ticks = 0;
        } else if power_mw.saturating_add(2500) <= self.limit_mw && self.drop_steps > 0 {
            self.headroom_ticks = self.headroom_ticks.saturating_add(1);
            if self.headroom_ticks >= 3 {
                self.drop_steps -= 1;
                self.headroom_ticks = 0;
            }
        } else {
            self.headroom_ticks = 0;
        }
    }

    pub fn apply(&self, base: Gm107VfPoint) -> Gm107VfPoint {
        if self.drop_steps == 0 {
            return base;
        }
        let gpc_n = base
            .gpc_n
            .saturating_sub(self.drop_steps)
            .max(40.min(base.gpc_n));
        let pwm_duty = base
            .pwm_duty
            .saturating_sub(self.drop_steps.saturating_mul(2))
            .max(0x44.min(base.pwm_duty));
        Gm107VfPoint {
            gpc_n,
            gpc_sdm: 0,
            pwm_duty,
        }
    }
}

impl Gm107VfCurve {
    pub const fn point_for_tier(&self, tier: Gm107ThermalTier) -> Gm107VfPoint {
        match tier {
            Gm107ThermalTier::Full => self.full,
            Gm107ThermalTier::Warm => self.warm,
            Gm107ThermalTier::Hot => self.hot,
        }
    }
}

/// Selects a live-verified Quadro K2200 V/F curve from hardware ASIC quality
/// (`entry_duty`), memory strap (`ramcfg`), and negotiated PCIe slot capability.
pub const fn select_k2200_vf_curve(
    entry_duty: u32,
    ramcfg: u8,
    pcie_link_width: u8,
    pcie_link_gen: u8,
) -> Gm107VfCurve {
    // Hardware-verified per-ramcfg GDDR5 timing profile (4x K2200 Wave 2 sweep):
    // - ramcfg=4: Mild (1) clean; Tight (2) / Aggressive (3) produce bit flips.
    // - ramcfg=6 (Samsung): Stock (0) optimal (Tight/Aggr add zero D2D gain).
    // - ramcfg=7: Aggressive (3) verified mm=0 at 54.0, 54.5 (1154.20 GFLOPS), and 55.0.
    let gddr5_profile = match ramcfg {
        4 => 1,
        7 => 3,
        _ => 0,
    };
    let dram_n2 = match ramcfg {
        4 => 32,
        6 => 26,
        _ => 29,
    };
    if pcie_link_width <= 4 || pcie_link_gen <= 2 {
        // Low-power / narrow PCH slot (e.g. 04:00.0 SLOT5 Gen2x4, 25 W spec).
        // 4-GPU thermal soak-verified (0 mismatches across 159 hot cycles @ 40C):
        // n=50 @ 0x50 (1100 mV) with stock XBAR/SYS fabric (80/80); n=52 flipped bits at 33-42C.
        Gm107VfCurve {
            full: Gm107VfPoint {
                gpc_n: 50,
                gpc_sdm: 0,
                pwm_duty: 0x50,
            },
            warm: Gm107VfPoint {
                gpc_n: 48,
                gpc_sdm: 0,
                pwm_duty: 0x48,
            },
            hot: Gm107VfPoint {
                gpc_n: 42,
                gpc_sdm: 0,
                pwm_duty: 0x42,
            },
            dram_n2,
            xbar_n: 80,
            sys_n: 80,
            gddr5_profile,
            idle_duty: K2200_MIN_IDLE_DUTY,
            idle_135mhz: true,
        }
    } else if entry_duty <= 0x36 {
        // Golden-sample high-ASIC full slot (e.g. 65:00.0 entry_duty=0x36, SLOT2 75 W).
        // Threshold <= 0x36 avoids promoting warm-booted standard cards (e.g. 17:00.0 at 42C).
        // Wave 3 soak-verified mm=0 at 0x58 (1150 mV); locked at 0x5c (1175 mV, -25 mV undervolt
        // with +25 mV margin), prof=3 & hard-cap dram_n2=29 (n=54 flipped @ 55C).
        Gm107VfCurve {
            full: Gm107VfPoint {
                gpc_n: 53,
                gpc_sdm: 0,
                pwm_duty: 0x5c,
            },
            warm: Gm107VfPoint {
                gpc_n: 52,
                gpc_sdm: 0,
                pwm_duty: 0x50,
            },
            hot: Gm107VfPoint {
                gpc_n: 48,
                gpc_sdm: 0,
                pwm_duty: 0x44,
            },
            dram_n2,
            xbar_n: 96,
            sys_n: 92,
            gddr5_profile,
            idle_duty: K2200_MIN_IDLE_DUTY,
            idle_135mhz: true,
        }
    } else {
        // Standard-ASIC full slot (e.g. 17:00.0 SLOT4 & b3:00.0 SLOT1).
        // Soak-verified mm=0 @ 48-50C with XBAR=96/SYS=92, dram_n2=32, prof=1 (n=52 flipped @ 47-52C).
        Gm107VfCurve {
            full: Gm107VfPoint {
                gpc_n: 50,
                gpc_sdm: 0,
                pwm_duty: 0x60,
            },
            warm: Gm107VfPoint {
                gpc_n: 50,
                gpc_sdm: 0,
                pwm_duty: 0x50,
            },
            hot: Gm107VfPoint {
                gpc_n: 44,
                gpc_sdm: 0,
                pwm_duty: 0x48,
            },
            dram_n2,
            xbar_n: 96,
            sys_n: 92,
            gddr5_profile,
            idle_duty: K2200_MIN_IDLE_DUTY,
            idle_135mhz: true,
        }
    }
}

/// Safely slides both GPCPLL multiplier and core PWM duty while already in P0.
/// Always raises voltage BEFORE raising clock, and lowers clock BEFORE lowering voltage.
#[inline(never)]
pub fn slide_gm107_k2200_vf_point(
    io: &mut impl RegisterIo,
    point: Gm107VfPoint,
    mut delay_us: impl FnMut(u32),
) -> Result<(), ClockError> {
    if !(22..=60).contains(&point.gpc_n)
        || !(K2200_MIN_ENTRY_DUTY..=K2200_MAX_DUTY).contains(&point.pwm_duty)
    {
        return Err(ClockError::UnsupportedBoard);
    }
    let cur_duty = read(io, PWM_DUTY)?;
    let cur_n = (read(io, GPC_COEFF)? >> 8) & 0xff;
    let cur_sdm = (read(io, GPC_SDM)? & 0xff) as u8;
    let pll_changed = cur_n != point.gpc_n || cur_sdm != point.gpc_sdm;
    if point.pwm_duty > cur_duty {
        set_voltage(io, point.pwm_duty, &mut delay_us)?;
        if pll_changed {
            slide_gm107_k2200_gpc(io, point.gpc_n, point.gpc_sdm, &mut delay_us)?;
        }
    } else if point.pwm_duty < cur_duty {
        if pll_changed {
            slide_gm107_k2200_gpc(io, point.gpc_n, point.gpc_sdm, &mut delay_us)?;
        }
        set_voltage(io, point.pwm_duty, &mut delay_us)?;
    } else if pll_changed {
        slide_gm107_k2200_gpc(io, point.gpc_n, point.gpc_sdm, &mut delay_us)?;
    }
    Ok(())
}

/// Raises a Quadro K2200 (`10de:13ba`, `10de:1097`) to a validated P0/OC operating point.
#[inline(never)]
pub fn boost_gm107_k2200(
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
    target: Gm107BoardTarget,
    mut delay_us: impl FnMut(u32),
) -> Result<SavedK2200Clock, K2200BoostError> {
    if device_id != K2200_PCI_DEVICE
        || subsystem_id != K2200_SUBSYSTEM_ID
        || !(36..=60).contains(&target.gpc_n)
        || !(K2200_MIN_ENTRY_DUTY..=K2200_MAX_DUTY).contains(&target.pwm_duty)
    {
        return Err(K2200BoostError::Preflight(ClockError::UnsupportedBoard));
    }
    let preflight = (|| -> Result<SavedK2200Clock, ClockError> {
        check(io, BOOT0, 0xfff0_0000, 0x1170_0000)?;
        let entry_coeff = read(io, GPC_COEFF)?;
        if (entry_coeff & 0xff) != 8 || ((entry_coeff >> 16) & 0x3f) != 2 {
            return Err(ClockError::Readback {
                offset: GPC_COEFF,
                value: entry_coeff,
            });
        }
        let entry_duty = read(io, PWM_DUTY)?;
        // Never accept an idle duty above the target duty (would lower voltage before enabling PLLs).
        let max_entry_duty = target.pwm_duty.min(K2200_MAX_DUTY);
        if !(K2200_MIN_IDLE_DUTY..=max_entry_duty).contains(&entry_duty) {
            return Err(ClockError::Readback {
                offset: PWM_DUTY,
                value: entry_duty,
            });
        }
        for (offset, mask, value) in [
            (PWM_PERIOD, u32::MAX, PERIOD),
            (MUX, GPC_MUX_BIT | HUBK07_MUX_BIT, 0),
            (GPC_PLL, u32::MAX, PLL_IDLE),
            (GPC_SDM, 0xffff_0000, 0x0200_0000),
            (GPC_DETECTOR_CONTROL, u32::MAX, 0xe600_1e00),
            (GPC_UPDATE, 0xffff_0000, 0x4100_0000),
            (GPC_REF_SOURCE, u32::MAX, 3),
            (GPC_REF_DIVIDER, u32::MAX, 0x8710_0606),
            (GPC_SOURCE, u32::MAX, 3),
            (GPC_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
            (HUBK07_PLL, u32::MAX, PLL_IDLE),
            (HUBK07_REF_SOURCE, u32::MAX, 3),
            (HUBK07_REF_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
            (HUBK07_SOURCE, u32::MAX, 0x2000_0003),
            (HUBK07_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
            (HUBK06_PLL, u32::MAX, PLL_IDLE),
            (HUBK06_REF_SOURCE, u32::MAX, 3),
            (HUBK06_REF_DIVIDER, u32::MAX, FALLBACK_DIVIDER),
        ] {
            check(io, offset, mask, value)?;
        }
        let hubk06_source = read(io, HUBK06_SOURCE)?;
        let hubk06_divider = match hubk06_source {
            0x2000_0003 => FALLBACK_DIVIDER,
            0x6000_0003 => 0x8120_0002,
            value => {
                return Err(ClockError::Readback {
                    offset: HUBK06_SOURCE,
                    value,
                });
            }
        };
        check(io, HUBK06_DIVIDER, u32::MAX, hubk06_divider)?;
        let entry_scale = read(io, GPC_DETECTOR_SCALE)?;
        let hub2clk_entry_divider = match (io.read32(HUB2CLK_SOURCE), io.read32(HUB2CLK_DIVIDER)) {
            (Ok(3), Ok(HUB2CLK_P8_DIVIDER)) => Some(HUB2CLK_P8_DIVIDER),
            _ => None,
        };
        Ok(SavedK2200Clock {
            inner: SavedGraphicsClock {
                hubk06_source,
                hubk06_divider,
                entry_coeff,
                entry_scale,
                slide: Slide::NotStarted,
                stage: Stage::Voltage,
            },
            entry_duty,
            hub2clk_entry_divider,
            hub2clk_boosted: false,
        })
    })();
    let mut saved = preflight.map_err(K2200BoostError::Preflight)?;
    let run = (|| -> Result<(), ClockError> {
        set_voltage(io, target.pwm_duty, &mut delay_us)?;
        saved.inner.stage = Stage::Gpc;
        enable_k2200_gpc(io, target.gpc_n, target.gpc_sdm, &mut delay_us)?;
        saved.inner.stage = Stage::HubK07;
        enable_hub_pll(
            io,
            HUBK07_PLL,
            HUBK07_REF_SOURCE,
            HUBK07_REF_DIVIDER,
            target.xbar_coeff,
            &mut delay_us,
        )?;
        change(io, MUX, HUBK07_MUX_BIT, HUBK07_MUX_BIT)?;
        check(io, MUX, HUBK07_MUX_BIT, HUBK07_MUX_BIT)?;
        change(io, HUBK07_SOURCE, SOURCE_PLL, SOURCE_PLL)?;
        saved.inner.stage = Stage::HubK06;
        enable_hub_pll(
            io,
            HUBK06_PLL,
            HUBK06_REF_SOURCE,
            HUBK06_REF_DIVIDER,
            target.sys_coeff,
            &mut delay_us,
        )?;
        change(io, HUBK06_DIVIDER, 0x3f00, 0)?;
        change(
            io,
            HUBK06_SOURCE,
            HUBK06_SOURCE_DIVIDER,
            HUBK06_SOURCE_DIVIDER,
        )?;
        change(io, HUBK06_SOURCE, HUBK06_SOURCE_PLL, HUBK06_SOURCE_PLL)?;
        if saved.hub2clk_entry_divider.is_some() {
            write(io, HUB2CLK_DIVIDER, HUB2CLK_P0_DIVIDER)?;
            saved.hub2clk_boosted = true;
            check(io, HUB2CLK_DIVIDER, u32::MAX, HUB2CLK_P0_DIVIDER)?;
        }
        verify_k2200_post_boost(
            io,
            saved.inner.entry_coeff,
            target.gpc_n,
            target.gpc_sdm,
            target.xbar_coeff,
            target.sys_coeff,
            target.pwm_duty,
        )
    })();
    if let Err(cause) = run {
        let recovery = restore_gm107_k2200_p0(io, saved, &mut delay_us);
        return Err(K2200BoostError::Transition { cause, recovery });
    }
    Ok(saved)
}

/// Alias matching the governor's restore call site.
#[inline(never)]
pub fn restore_gm107_k2200(
    io: &mut impl RegisterIo,
    saved: SavedK2200Clock,
    delay_us: impl FnMut(u32),
) -> Result<(), K2200RestoreError> {
    restore_gm107_k2200_p0(io, saved, delay_us)
}

/// Glitchlessly slides the active K2200 GPCPLL multiplier while already in P0.
#[inline(never)]
pub fn slide_gm107_k2200_gpc(
    io: &mut impl RegisterIo,
    gpc_n: u32,
    gpc_sdm: u8,
    mut delay_us: impl FnMut(u32),
) -> Result<(), ClockError> {
    if !(22..=60).contains(&gpc_n) {
        return Err(ClockError::UnsupportedBoard);
    }
    let mux = read(io, MUX)?;
    if (mux & GPC_MUX_BIT) == 0 {
        return Err(ClockError::Readback {
            offset: MUX,
            value: mux,
        });
    }
    let pll = read(io, GPC_PLL)?;
    if (pll & PLL_ACTIVE) != PLL_ACTIVE {
        return Err(ClockError::Readback {
            offset: GPC_PLL,
            value: pll,
        });
    }
    let limits = read(io, GPC_UPDATE)? & !(UPDATE_SETUP | UPDATE_TRIGGER);
    let sdm = read(io, GPC_SDM)?;
    let sdm_byte = u32::from(gpc_sdm);
    write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
    write(io, GPC_SDM, (sdm & !0xff00) | (sdm_byte << 8))?;
    change(io, GPC_COEFF, 0xff00, gpc_n << 8)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP | UPDATE_TRIGGER)?;
    check(
        io,
        GPC_UPDATE,
        UPDATE_SETUP | UPDATE_TRIGGER,
        UPDATE_SETUP | UPDATE_TRIGGER,
    )?;
    delay_us(1);
    poll(
        io,
        GPC_COMPLETION,
        UPDATE_DONE | 0xff,
        UPDATE_DONE | gpc_n,
        GPC_UPDATE_WAIT_US,
        &mut delay_us,
    )?;
    write(io, GPC_SDM, (sdm & !0xffff) | (sdm_byte << 8) | sdm_byte)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
    write(io, GPC_UPDATE, limits)
}

/// Lowers GPC bypass divider (optional 135 MHz) and PWM duty while already in P8 bypass.
/// Always lowers clock BEFORE lowering voltage.
#[inline(never)]
pub fn enter_gm107_k2200_deep_idle(
    io: &mut impl RegisterIo,
    idle_duty: u32,
    use_135mhz: bool,
    mut delay_us: impl FnMut(u32),
) -> Result<(), ClockError> {
    let mux = read(io, MUX)?;
    if (mux & GPC_MUX_BIT) != 0 {
        return Err(ClockError::Readback {
            offset: MUX,
            value: mux,
        });
    }
    if use_135mhz {
        write(io, GPC_DIVIDER, K2200_DEEP_IDLE_GPC_DIVIDER)?;
        check(io, GPC_DIVIDER, u32::MAX, K2200_DEEP_IDLE_GPC_DIVIDER)?;
    }
    if (K2200_MIN_IDLE_DUTY..=K2200_MAX_DUTY).contains(&idle_duty) {
        if let Err(err) = set_voltage(io, idle_duty, &mut delay_us) {
            if use_135mhz {
                let _ = write(io, GPC_DIVIDER, FALLBACK_DIVIDER);
            }
            return Err(err);
        }
    }
    Ok(())
}

/// Leaves deep idle before boosting back to P0: raises voltage FIRST, then restores divider.
#[inline(never)]
pub fn leave_gm107_k2200_deep_idle(
    io: &mut impl RegisterIo,
    entry_duty: u32,
    mut delay_us: impl FnMut(u32),
) -> Result<(), ClockError> {
    if !(K2200_MIN_IDLE_DUTY..=K2200_MAX_DUTY).contains(&entry_duty) {
        return Err(ClockError::UnsupportedBoard);
    }
    set_voltage(io, entry_duty, &mut delay_us)?;
    write(io, GPC_DIVIDER, FALLBACK_DIVIDER)?;
    check(io, GPC_DIVIDER, u32::MAX, FALLBACK_DIVIDER)
}

#[cfg(test)]
#[path = "gm107_p0_boost_tests.rs"]
mod tests;
