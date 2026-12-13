//! Fuzz the G-code -> dispatcher -> motion planner pipeline.
//!
//! Each input is a G-code program. Every line goes through
//! `dispatcher::dispatch_line`, and motion actions are applied to a
//! `MotionPlanner` exactly as the firmware's motion task does
//! (`firmware/src/main.rs`), draining the queue after each move. A program
//! from an SD card or the serial console is untrusted input, so nothing here
//! may panic (overflow included: fuzz builds keep debug assertions).
#![no_main]
#![forbid(unsafe_code)]

use dispatcher::{dispatch_line, DispatchAction};
use libfuzzer_sys::fuzz_target;
use motion_planner::{MotionCommand, MotionPlanner};

fn apply(planner: &mut MotionPlanner, action: DispatchAction) {
    let DispatchAction::Motion(cmd) = action else {
        return;
    };
    match cmd {
        MotionCommand::LinearMove {
            target,
            feedrate_mm_min,
            is_rapid,
        } => {
            let has_extrusion = target.e.is_some();
            let feedrate = (feedrate_mm_min > 0.0).then_some(feedrate_mm_min);
            let n = planner.plan_linear_move(&target, feedrate, has_extrusion && !is_rapid);
            for _ in 0..n {
                let _ = planner.next_segment();
            }
        }
        MotionCommand::Home { x, y, z } => planner.mark_homed(x, y, z),
        MotionCommand::SetAbsolute => planner.set_absolute(),
        MotionCommand::SetRelative => planner.set_relative(),
        MotionCommand::SetPosition { axes } => planner.set_position(&axes),
        MotionCommand::SetStepsPerMm { axes } => planner.set_steps_per_mm(&axes),
        MotionCommand::SetMaxFeedrate { axes } => planner.set_max_feedrate(&axes),
        MotionCommand::SetMaxAccelPerAxis { axes } => planner.set_max_accel(&axes),
        MotionCommand::SetAcceleration {
            print_accel,
            travel_accel,
        } => planner.set_acceleration(print_accel, travel_accel),
        MotionCommand::EmergencyStop => planner.emergency_stop(),
        MotionCommand::ReportPosition => {
            let _ = planner.position_mm();
        }
        _ => {}
    }
}

fuzz_target!(|data: &[u8]| {
    let Ok(program) = core::str::from_utf8(data) else {
        return;
    };
    let mut planner = MotionPlanner::new();
    for line in program.lines().take(64) {
        let (primary, secondary) = dispatch_line(line);
        apply(&mut planner, primary);
        if let Some(action) = secondary {
            apply(&mut planner, action);
        }
    }
});
