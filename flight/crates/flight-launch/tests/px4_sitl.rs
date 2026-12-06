//! Launches real PX4 SITL (SIH physics, no Gazebo) if this machine has it:
//! `FLIGHT_PX4_DIR` or the `flight-px4-gz:latest` image.
//!
//!     cargo test -p flight-launch -- --ignored --nocapture

use std::time::Duration;

use flight_core::{
    Airframe, Backend, GeoPoint, MavPorts, ModuleFactory, ModuleKind, ModuleStatus, SimContext,
    TestVerdict,
};
use flight_launch::Factory;
use tokio::sync::{broadcast, watch};

#[tokio::test]
#[ignore = "needs PX4 (FLIGHT_PX4_DIR or the flight-px4-gz image); binds udp 14540"]
async fn px4_sih_sends_mavlink_on_api_port() {
    let factory = Factory::from_env();
    let (_, avail) = &factory.available(ModuleKind::Autopilot)[0];
    if let Err(why) = avail {
        eprintln!("skipping: {why}");
        return;
    }
    let (log_tx, mut log_rx) = broadcast::channel(4096);
    let (_telem_tx, telem_rx) = watch::channel(None);
    let ctx = SimContext {
        airframe: Airframe::Quadrotor,
        home: GeoPoint::PX4_DEFAULT_HOME,
        ports: MavPorts::default(),
        physics_backend: Backend::Simulated,
        gui: false,
        telemetry: telem_rx,
        log: log_tx,
    };
    tokio::spawn(async move {
        while let Ok(l) = log_rx.recv().await {
            eprintln!("[{}] {}", l.source, l.text);
        }
    });

    // PX4's API link sends to 14540 once it has started.
    let sock = tokio::net::UdpSocket::bind("0.0.0.0:14540")
        .await
        .expect("bind udp 14540");
    let mut px4 = factory
        .create(ModuleKind::Autopilot, Backend::Real)
        .unwrap();
    px4.start(&ctx).await.expect("PX4 starts");
    assert!(
        matches!(px4.status(), ModuleStatus::Running(_)),
        "{:?}",
        px4.status()
    );

    let mut buf = [0u8; 512];
    let (n, from) = tokio::time::timeout(Duration::from_secs(20), sock.recv_from(&mut buf))
        .await
        .expect("MAVLink within 20 s")
        .unwrap();
    // MAVLink v2 (0xFD) or v1 (0xFE) frame start.
    assert!(
        n > 0 && (buf[0] == 0xFD || buf[0] == 0xFE),
        "{n} bytes from {from}: {:02x?}",
        &buf[..n.min(16)]
    );

    px4.stop().await.unwrap();
    assert_eq!(px4.status(), ModuleStatus::Stopped);
    px4.stop().await.unwrap();
}

/// Flies the `box` mission end to end against real PX4 with SIH physics and
/// requires the verdict to be `Passed` -- the `px4-sih` preset, headless.
///
/// This is the regression test for the PX4 v1.18 fixes: the RETURN_TO_LAUNCH
/// mission item's frame (fixed-wing only), the `PX4_PARAM_*` overrides in
/// `env::px4_env`, and the mission timeout derived from
/// `Airframe::cruise_speed_ms`.
async fn px4_sih_box_mission(airframe: Airframe) {
    let factory = Factory::from_env();
    let (_, avail) = &factory.available(ModuleKind::Autopilot)[0];
    if let Err(why) = avail {
        eprintln!("skipping: {why}");
        return;
    }
    let (log_tx, mut log_rx) = broadcast::channel(4096);
    let (_telem_tx, telem_rx) = watch::channel(None);
    let home = GeoPoint::PX4_DEFAULT_HOME;
    let ctx = SimContext {
        airframe,
        home,
        ports: MavPorts::default(),
        physics_backend: Backend::Simulated,
        gui: false,
        telemetry: telem_rx,
        log: log_tx,
    };
    tokio::spawn(async move {
        while let Ok(l) = log_rx.recv().await {
            eprintln!("[{}] {}", l.source, l.text);
        }
    });

    // Bind the API port before PX4 starts so no heartbeat is missed.
    let vehicle = flight_mav::VehicleLink::connect(MavPorts::default())
        .await
        .expect("bind the API port");
    let mut px4 = factory
        .create(ModuleKind::Autopilot, Backend::Real)
        .unwrap();
    px4.start(&ctx).await.expect("PX4 starts");

    let mission = flight_core::Mission::builtin("box", airframe, home).unwrap();
    let (report_tx, _report_rx) = watch::channel(None);
    let report = flight_mav::run_mission_test(&*vehicle, &mission, &report_tx).await;

    px4.stop().await.unwrap();

    for c in &report.checks {
        eprintln!("  {:?} {} at {:?} s {}", c.state, c.name, c.at_s, c.detail);
    }
    assert_eq!(
        report.verdict,
        TestVerdict::Passed,
        "{airframe:?} box mission: {report:#?}"
    );
}

#[tokio::test]
#[ignore = "needs PX4 (FLIGHT_PX4_DIR or the flight-px4-gz image); binds udp 14540"]
async fn px4_sih_quadrotor_flies_the_box_mission() {
    px4_sih_box_mission(Airframe::Quadrotor).await;
}

#[tokio::test]
#[ignore = "needs PX4 (FLIGHT_PX4_DIR or the flight-px4-gz image); binds udp 14540"]
async fn px4_sih_fixed_wing_flies_the_box_mission() {
    px4_sih_box_mission(Airframe::FixedWing).await;
}

/// Brings up `gz sim` on PX4's world and checks the module reaches Running --
/// i.e. the server started, `gz service` answered `/world/<w>/scene/info`, and
/// the model got spawned. Needs `gz` on PATH as well as PX4 (the world SDF and
/// the models live in the PX4 checkout); `nix develop ./flight` provides it.
#[tokio::test]
#[ignore = "needs gz on PATH and PX4 (FLIGHT_PX4_DIR); binds gz-transport ports"]
async fn gz_sim_serves_px4s_world() {
    let factory = Factory::from_env();
    let (_, avail) = &factory.available(ModuleKind::Physics)[0];
    if let Err(why) = avail {
        eprintln!("skipping: {why}");
        return;
    }
    let (log_tx, mut log_rx) = broadcast::channel(4096);
    let (_telem_tx, telem_rx) = watch::channel(None);
    let ctx = SimContext {
        airframe: Airframe::Quadrotor,
        home: GeoPoint::PX4_DEFAULT_HOME,
        ports: MavPorts::default(),
        // Real: PX4 would be the one spawning its model, so the Gazebo module
        // only has to stand up the world.
        physics_backend: Backend::Real,
        gui: false,
        telemetry: telem_rx,
        log: log_tx,
    };
    tokio::spawn(async move {
        while let Ok(l) = log_rx.recv().await {
            eprintln!("[{}] {}", l.source, l.text);
        }
    });

    let mut gz = factory.create(ModuleKind::Physics, Backend::Real).unwrap();
    gz.start(&ctx).await.expect("gz sim starts and serves the world");
    assert!(
        matches!(gz.status(), ModuleStatus::Running(_)),
        "{:?}",
        gz.status()
    );
    gz.stop().await.unwrap();
    assert_eq!(gz.status(), ModuleStatus::Stopped);
}
