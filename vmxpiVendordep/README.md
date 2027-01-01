# VMXPi Vendordep

WPILib vendordep for the Studica VMXPi board and the devices attached to it.

## Contents

Native C++ (`frc/vmxpi/...`) and Java (`edu.wpi.first.wpilibj.vmxpi...`) drivers for:

- Analog input / Sharp distance sensor
- Digital input, digital output, light tower, onboard IO
- PWM, servo, motor
- Quadrature encoder, duty-cycle encoder
- I2C
- Ping/echo ultrasonic
- Onboard IMU (`VMXPiIMU`, `VMXPiNavX`, `VMXPiGyro`)
- CAN and CAN protocol devices (`VMXPiCAN`, `VMXPiTitan`, `VMXPiParsec`,
  `VMXPiColore`, `VMXPiNavx3`)

The Java low-level VMXPi API is bundled under `com.studica.vmx`. It is generated
from the MIT-licensed VMXPi HAL SWIG bindings and loaded from the native
`vmxpiVendordep` library through JNI.

## Requirements

- VMXPi SDK headers and `libvmxpi_hal_cpp` (normally shipped with the Studica
  VMXPi SDK). Point `VMXPI_SDK_DIR` at the directory containing `VMXPi.h`:

  ```sh
  export VMXPI_SDK_DIR=/path/to/vmxpi-sdk
  ```

  If the variable is not set, the build checks `/home/linux/Downloads/vmxpi`,
  `/usr/local`, and `/opt/vmxpi`.
- A JDK (JNI headers are needed to build the Java native bindings).

## Build

From the allwpilib root:

```sh
./gradlew :vmxpiVendordep:build
```

or with CMake:

```sh
cmake -S . -B build -DVMXPI_SDK_DIR=/path/to/vmxpi-sdk
cmake --build build --target vmxpiVendordep
```

Bazel additionally needs the SDK passed explicitly, for example:

```sh
bazel build //vmxpiVendordep:vmxpi-cpp.static \
  --copt=-I$VMXPI_SDK_DIR --linkopt=-L$VMXPI_SDK_DIR --linkopt=-lvmxpi_hal_cpp
```

## Java usage

The published `vmxpiVendordep-cpp` native library contains the JNI entry points
as well as the C++ driver library. Java robot projects must include the
vendordep's JNI dependency (declared in `VMXPiVendordep.json`) so the
`vmxpiVendordep` native library is on `java.library.path`.

```java
import edu.wpi.first.wpilibj.vmxpi.dio.VMXPiDigitalInput;

var button = new VMXPiDigitalInput(0);
boolean pressed = button.get();
button.close();
```

## Simulation

In WPILib simulation (`frc::RobotBase::IsSimulation()` / `RobotBase.isSimulation()`)
the process-wide runtime never creates a `VMXPi` instance, so no VMXPi hardware is
opened. Drivers can still be constructed; setters are no-ops and getters return
zero/false defaults. `VMXPiGyro` additionally honors the `Gyro:VMXPiGyro` SimDevice
when HAL simulation is running. Passing an explicitly opened `std::shared_ptr<VMXPi>`
to a C++ driver constructor still uses that instance.

## Regenerating the Java bindings

The sources under `src/main/java/com/studica/vmx` and
`src/main/native/cpp/jni/vmxpiVendordepJAVA_wrap.*` are generated from
`src/main/swig/vmxpiVendordep.i` and the SDK headers. They were generated with
SWIG 4.0.2; later SWIG releases change the generated Java signatures. To verify
or regenerate:

```sh
export VMXPI_SDK_DIR=/path/to/vmxpi-sdk
export SWIG=/path/to/swig-4.0.2
python3 vmxpiVendordep/scripts/regenerate-swig.py --check
python3 vmxpiVendordep/scripts/regenerate-swig.py
```

The script adds the JNI library loader and the two `@SuppressWarnings("this-escape")`
annotations that the checked-in generated sources carry.

## Notes

- All VMXPi SDK access from the process is serialized through a shared recursive
  mutex; classes are safe to call from multiple threads.
- CAN protocol devices share one process-wide CAN receive stream and blackboard.
- The VMXPi next to the board is a fixed onboard device: `VMXPiNavX` accepts the
  Studica `NavXComType`/update-rate constructors for API compatibility, but the
  onboard AHRS always uses the process-wide VMXPi instance.
- SDK errors and warnings are reported through the WPILib error reporter
  (`FRC_ReportError`/`FRC_ReportWarning` in C++, `DriverStation` in Java) instead
  of writing directly to stderr.
