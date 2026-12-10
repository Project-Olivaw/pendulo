"""What this manual is about. Everything project-specific that the shared tools need lives here."""
NAME = "Péndulo"
SUBTITLE = "A two-wheel robot that balances on stepper motors"
SUMMARY = ("Two NEMA 17 steppers, two TMC2209 drivers, an IMU and an ESP32 in a printed frame that stands on two "
           "wheels. 13 printed pieces and one test piece, 30 M3 screws, 22 heat-set inserts. The robot in these "
           "pictures has not been built yet: the manual is drawn from the CAD so the build finds its mistakes on "
           "paper first.")
AUTHOR = "Juan Manuel Young Hoyos"
HANDLE = "@Youngermaster"
VERSION = "0.1"
PLACE_DATE = "Medellín, December 2026"
REPO = "https://github.com/Project-Olivaw/pendulo"
KEYWORDS = "3D printing, self-balancing robot, inverted pendulum, LQR, Kalman filter, ESP32, TMC2209, Rust"
PDF = "pendulo-assembly-manual.pdf"
STEP = "hardware/cad/pendulo-assembly.step"          # from the repository root

# (label, link, what is there)
LINKS = [
    ("This robot", REPO, "This robot: CAD, firmware, simulator, derivations, this manual"),
    ("Build guide", REPO + "/tree/master/docs", "The guide: parts, wiring, flashing, bring-up, tuning"),
    ("Project Olivaw", "https://github.com/Project-Olivaw", "Everything else in Project Olivaw"),
]
FACTS = [("Pieces", "13 printed, 2 NEMA 17, 2 TMC2209, ESP32, IMU, 3S LiPo"),
         ("Status", "Designed and simulated. Not built yet.")]

CONTENT_MODULES = ["content_a", "content_b"]
SHOT_MODULES = ["shots_a", "shots_b"]

# part-name prefix -> colour, first match wins. Screws, washers and inserts are coloured by the kit.
COLORS = [
    ("side_plate", "#59636e"), ("battery_tray", "#7d8894"), ("deck", "#8d99a6"), ("top_plate", "#f28c28"),
    ("board_clamp", "#f28c28"), ("bumper", "#2b3340"), ("wheel", "#6b7682"), ("tyre", "#2b3340"),
    ("fit_hub", "#6b7682"),
    ("ref_motor", "#4a8fe0"), ("ref_strap", "#3b4652"), ("bat_", "#e9cf6a"),
    ("pcb_proto", "#3c8d5a"), ("pcb_esp32", "#2b3340"), ("pcb_tmc", "#b5343c"), ("pcb_buck", "#2f6fb5"),
    ("pcb_imu", "#7a52c7"), ("blk_cap", "#3b4652"), ("blk_switch", "#d7263d"), ("blk_", "#aab3bb"),
    ("m2_", "#2e9e4f"),
]
