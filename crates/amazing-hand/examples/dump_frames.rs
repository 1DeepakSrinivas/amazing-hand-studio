//! Print the SYNC WRITE frames a few gestures produce on the simulator.
//! Used to cross-check the firmware's C implementation (firmware/tests/host).
use amazing_hand::{bus::Bus, config::Config, hand::Hands, sim::SimBus, Model};

fn main() {
    for (cfg, ids, model, name) in [
        (
            Config::default_right(),
            (1..=8).collect::<Vec<u8>>(),
            Model::Scs0009,
            "open",
        ),
        (
            Config::default_both(),
            (1..=8).chain(11..=18).collect(),
            Model::Scs0009,
            "spread",
        ),
    ] {
        let sim = SimBus::new(model, ids);
        let log = sim.log.clone();
        let mut hands = Hands::new(Bus::new(Box::new(sim)), cfg);
        hands.run_gesture(name).unwrap();
        for f in log.lock().unwrap().iter() {
            let hex: Vec<String> = f.iter().map(|b| format!("0x{b:02x}")).collect();
            println!("{name}: {}", hex.join(", "));
        }
    }
}
