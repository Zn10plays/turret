# Configuration

One YAML file: `/etc/turret/turret.yaml` for the installed service (created from
`config/turret.yaml`), `config/dev.yaml` for development. Every key is optional.
Unknown keys and out-of-range values are errors, so a typo is never ignored.
Relative paths are relative to the file.

```bash
turretd --config FILE --check        # is it valid?
sudo turretctl restart               # apply a change; the motors disarm
```

| Key | Default | Meaning |
|---|---|---|
| `service.name` | turret | shown on the page |
| `service.loan_socket` | none | for `turretctl borrow`; also stops a second instance |
| `service.state_dir` | none | presets saved from the page, last position |
| `service.network_control` | false | hotspot switch on the page |
| `motion.driver` | moteus | `moteus`, `sim`, `none` |
| `motion.yaw.*`, `motion.pitch.*` | see file | `motor_id`, `can_bus`, `direction`, `min_rev`, `max_rev`, `max_speed`, `accel_limit`, `goto_speed`, `max_torque` |
| `motion.teleop.*` | see file | stick feel: `gain`, `max`, `deadzone`, `expo` per axis, `fine_scale` |
| `motion.control_rate_hz` | 200 | |
| `motion.watchdog_s` | 0.1 | moteus stops after this long without a command |
| `motion.trip_margin_rev` | 0.03 | how far past a limit trips |
| `motion.soft_limit_margin_rev` | 0.01 | kept clear of each limit |
| `motion.max_slip_rev` | 0.1 | trips when an axis is this far from where it is being steered |
| `motion.check_position` | true | confirm the position before arming when it may have changed; needed without an output encoder |
| `motion.hold_entry_speed` | 0.02 | below this a stopped axis holds its position |
| `motion.lost_source_disarm_s` | 5 | |
| `motion.retry_s` | 2 | while the motors are unavailable |
| `input.ps4_enabled` | true | |
| `input.web_jog_timeout_ms` | 300 | |
| `cameras.driver` | basler | `basler`, `sim`, `none` |
| `cameras.autostart` | true | |
| `cameras.left_serial`, `right_serial` | empty | empty = any unclaimed camera |
| `cameras.pixel_format` | Mono8 | |
| `cameras.sync` | auto | `auto`, `cable`, `software`, `free` |
| `cameras.presets`, `default_preset` | full, fast | `name`, `width`, `height` (0 = full), `exposure_us`, `gain_db`, `frame_rate_hz` |
| `cameras.sim_count` | 1 | simulated cameras |
| `cameras.hotplug_poll_s` | 2 | |
| `cameras.view_fps`, `view_max_width`, `jpeg_quality` | 15, 1024, 80 | browser video only |
| `cameras.snapshot_dir`, `snapshot_min_free_mb` | snapshots, 300 | |
| `web.enabled`, `bind`, `port`, `root` | true, 0.0.0.0, 8080, web | |

**Travel limits** can be narrowed here but never widened: +-0.5 rev is fixed in
code (`kHardTravelLimitRev` in `include/turret/motion/gimbal.h`).
