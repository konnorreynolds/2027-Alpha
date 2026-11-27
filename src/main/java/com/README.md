# navX for WPILib 2027 (local, no vendordep) Made with unsupervised Claude, use at your own discretion.

Drop-in replacement for Studica's 2026 `com.studica.frc.AHRS`, written in pure Java against WPILib 2027 (alpha 7) and SystemCore. Same package, same class, same public methods, so existing code keeps compiling.

## Install

1. Delete `vendordeps/NavX.json`.
2. Copy `src/main/java/com/studica/frc/` into your project's `src/main/java/com/studica/frc/`.
3. Keep `LICENSE-navX.txt` in the project. The protocol and IO code is Kauai Labs MIT code, and the license must travel with it.

```java
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

AHRS gyro = new AHRS(NavXComType.kUSB1);   // or kI2C
gyro.getRotation2d();   // CCW+, continuous
gyro.getYaw();          // -180..180, CW+ (navX convention)
gyro.zeroYaw();
```

If your code still uses the 2024 API (`com.kauailabs.navx.frc.AHRS`, `new AHRS(SPI.Port.kMXP)`), change the import to `com.studica.frc.AHRS` and the constructor to `new AHRS(NavXComType.kUSB1)` or `kI2C`.

## Transports on SystemCore

| NavXComType | 2027 behavior |
|---|---|
| `kUSB1` / `kUSB2` | `/dev/ttyACM0` / `/dev/ttyACM1`. WPILib's `SerialPort` is a stub on SystemCore in alpha 7, so this opens the tty directly and sets raw mode with `stty`. |
| `kI2C` / `kI2C_Port1` | SystemCore I2C port 0 / 1, address 0x32. `kI2C_Port1` is new. |
| `kMXP_SPI` / `kMXP_UART` | Not available (no MXP, no SPI class in 2027). Reports a DS error and stays disconnected. |

In simulation every type uses the `navX-Sensor[port]` SimDevice (Yaw, Pitch, Roll, Rate, Connected, and so on), the same as before.

## Differences from Studica 2026

- Dashboard: implements `TelemetryLoggable` (type "Gyro", field "Value") instead of `NTSendable`, which no longer exists in 2027.
- `getRate()` returns degrees per second. The Kauai source returned degrees per sample and wrapped incorrectly.
- `getAngle()` counts rollovers on every sample. The original lost a turn if you didn't call it at least once per 180 degrees.
- `getRobotCentricVelocityY()` and `getRobotCentricVelocityZ()` return Y and Z. Studica 2026 returned X for both.
- Quaternion and `getRotation3d()` now populate on boards without the velocity/displacement capability. In the Kauai code they always read 0 on that path.
- Robot-centric velocity rotates the world-frame velocity into the body frame using the quaternion. Studica's native code isn't public, so this is a reimplementation. It's experimental, like the original.
