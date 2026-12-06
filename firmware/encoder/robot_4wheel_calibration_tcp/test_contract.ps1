param([string]$SketchPath = (Join-Path $PSScriptRoot 'robot_4wheel_calibration_tcp.ino'))
$ErrorActionPreference = 'Stop'
if (-not (Test-Path -LiteralPath $SketchPath)) { Write-Host 'FAIL: calibration TCP sketch is missing (intentional red phase)'; exit 1 }
$source = Get-Content -LiteralPath $SketchPath -Raw
$errors = [System.Collections.Generic.List[string]]::new()
function Check([bool]$ok, [string]$message) { if (-not $ok) { $script:errors.Add($message) } }
Check ($source -match '#include <WiFi\.h>') 'WiFi include missing'
Check ($source -match 'Serial\.begin\(115200\)') '115200 UART required'
Check ($source -match 'WIFI_SSID|SSID') 'compile-time SSID missing'
Check ($source -match 'LAPTOP_HOST') 'laptop host missing'
Check ($source -match 'TCP_PORT[^\r\n]*5000') 'TCP port 5000 missing'
Check ($source -match 'crc8Maxim\(const char \*data, size_t length\)') 'CRC helper missing'
Check ($source -match 'availableForWrite\(\).*frameLength|frameLength.*availableForWrite\(') 'UART whole-frame backpressure check missing'
Check ($source -notmatch 'tcp\.availableForWrite\s*\(') 'NetworkClient inherits Print::availableForWrite() = 0; TCP frames would never send'
Check ($source -match 'WATCHDOG_MS\s*=\s*300') '300ms watchdog missing'
Check ($source -match 'wheelNames\[WHEEL_COUNT\].*"FL".*"FR".*"RR".*"RL"') 'wheel labels missing'
foreach ($command in @('PING','STOP','ARM','DISARM','VEL','SPEED','RAW','STATUS','ZERO','SELFTEST','WHEEL')) { Check ($source -match ('"' + $command + '"')) "command $command missing" }
Check (([regex]::Matches($source, 'attachInterrupt\(')).Count -eq 8) 'exactly eight encoder interrupts required'
Check ($source -notmatch '(?i)\bBluetoothSerial\b|\bBluetooth\b|\bBLE\b|/odom|\bjoint_states\b|\bROS\b') 'forbidden Bluetooth/odometry symbol'
Check ($source -match 'bool armed\s*=\s*false') 'startup must be disarmed'
Check (-not ($source -match 'void isr[^(]+\([^)]*\)\s*\{[^}]*Serial\.')) 'ISR must not use Serial'
Check ($source -match 'HELLO') 'HELLO support missing'
Check ($source -match 'TCPClient|WiFiClient') 'TCP client missing'
Check ($source -match 'transport') 'transport indicator missing'
$python = @'
def crc8_maxim(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8): crc = (crc >> 1) ^ 0x8c if crc & 1 else crc >> 1
    return crc
assert crc8_maxim(b'123456789') == 0xa1
assert f'{crc8_maxim(b"@PING,seq=-12"):02X}' == '0E'
print('PASS: CRC-8/MAXIM vectors')
'@
$temp = Join-Path $env:TEMP 'mecanum_calibration_tcp_crc_contract.py'
Set-Content -LiteralPath $temp -Value $python -Encoding utf8
python $temp
Remove-Item -LiteralPath $temp -Force
if ($errors.Count) { $errors | ForEach-Object { Write-Host "FAIL: $_" }; exit 1 }
Write-Host 'PASS: calibration TCP firmware contract'
