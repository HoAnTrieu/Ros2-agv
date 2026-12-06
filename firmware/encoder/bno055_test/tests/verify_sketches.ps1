$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$i2c = Join-Path $root 'bno055_i2c_test\bno055_i2c_test.ino'
$uart = Join-Path $root 'bno055_uart_test\bno055_uart_test.ino'

foreach ($file in @($i2c, $uart)) {
  if (-not (Test-Path $file)) { throw "Missing sketch: $file" }
}

$i2cSource = Get-Content $i2c -Raw
$uartSource = Get-Content $uart -Raw

if ($i2cSource -notmatch 'Wire\.begin\(SDA_PIN, SCL_PIN') { throw 'I2C sketch must explicitly initialise the I2C pins.' }
if ($i2cSource -notmatch 'BNO055_ADDRESS_A') { throw 'I2C sketch must test BNO055 address 0x28.' }
if ($i2cSource -notmatch 'BNO055_ADDRESS_B') { throw 'I2C sketch must test BNO055 address 0x29.' }
if ($i2cSource -notmatch 'CHIP_ID') { throw 'I2C sketch must validate the BNO055 chip ID.' }

if ($uartSource -notmatch 'HardwareSerial') { throw 'UART sketch must use a hardware UART.' }
if ($uartSource -notmatch '0xAA') { throw 'UART sketch must send BNO055 protocol frames.' }
if ($uartSource -notmatch 'CHIP_ID') { throw 'UART sketch must validate the BNO055 chip ID.' }
if ($uartSource -notmatch 'EULER_H_LSB') { throw 'UART sketch must read Euler angles.' }

Write-Host 'Static sketch checks passed.'
