Based on installed upstream commit 124df96008ad83bb51e7a8911baa8ad0903b1632
from https://github.com/Khuuxuanngoc/MKE_I2C_MotorDriver_lib .

Local patch: retain Wire endTransmission status, expose lastError(), abort failed
reads and report short reads as code 5. Command IDs, speed scale, byte order,
duration packing and all existing method signatures remain unchanged.

ACK proves bus transport only; it does not prove motor motion or slave semantics.
