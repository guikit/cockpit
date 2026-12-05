# guikit/cockpit

Avionics Primary Flight Display (`AttitudeView`) and Automotive Digital Instrument Cluster (`CarClusterView`) widgets for **[GuiKit](https://github.com/guikit/guikit)**.

## SAST Tools

[![PVS-Studio](https://img.shields.io/badge/PVS--Studio-SAST%20Verified-01a8e5?style=for-the-badge)](https://pvs-studio.com/pvs-studio/?utm_source=website&utm_medium=github&utm_campaign=open_source)

[PVS-Studio](https://pvs-studio.com/pvs-studio/?utm_source=website&utm_medium=github&utm_campaign=open_source) - static code analyzer for Enterprise (C, C++, C#, Go, and Java) and Web (JS and TS) development.

## Screenshots

| **Avionics Primary Flight Display (`AttitudeView`)** | **Automotive Cockpit & ADAS (`CarClusterView`)** |
| :---: | :---: |
| ![Attitude PFD](docs/screenshots/attitude_pfd.png) | ![Car Cluster](docs/screenshots/car_cluster.png) |

## Widgets

- **`guikit::cockpit::AttitudeView`**: Vector Primary Flight Display (PFD) with artificial horizon, pitch ladder, bank angle arc, airspeed/altitude tapes, vertical speed indicator, slip/skid ball, and compass rose.
- **`guikit::cockpit::CarClusterView`**: Digital automotive cockpit instrument cluster with speedometer, tachometer, gear/range indicators, telltales, and ADAS lane visualization.

## Quick Usage

```cpp
#include "guikit/guikit.hpp"
#include "guikit/cockpit.hpp"

guikit::cockpit::AttitudeView(ui, flightTelemetry, {.height = guikit::SizeMode::Stretch});
guikit::cockpit::CarClusterView(ui, vehicleTelemetry, {.height = guikit::SizeMode::Stretch});
```

## CMake Integration

```cmake
add_subdirectory(guikit)
add_subdirectory(cockpit)

target_link_libraries(my_app PRIVATE guikit::guikit guikit::cockpit)
```

For the unified workspace and full **GuiKit Showroom** interactive showcase (`guikit_showroom`), see **[`guikit/bundle`](https://github.com/guikit/bundle)**.

## License

BSD Zero Clause License (`0BSD`). See [LICENSE](LICENSE) for details.
