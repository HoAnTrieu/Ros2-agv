param([string]$SketchPath = (Join-Path $PSScriptRoot 'robot_4wheel_uart_debug.ino'))
$ErrorActionPreference = 'Stop'
$sketch = $SketchPath
if (-not (Test-Path $sketch)) {
    Write-Error "FAIL: missing UART debug sketch: $sketch"
    exit 1
}
$source = Get-Content -LiteralPath $sketch -Raw
$errors = [System.Collections.Generic.List[string]]::new()
function Check([bool]$condition, [string]$message) {
    if (-not $condition) { $script:errors.Add($message) }
}
Check ($source -match 'Serial\.begin\(230400\)') 'USB Serial baud must be 230400'
Check ($source -notmatch '(?i)\b(?:Bluetooth|BLE|BluetoothSerial)\b') 'Bluetooth is forbidden in debug sketch'
Check ($source -match 'PWM_PERIOD_US\s*=\s*2000') '500 Hz software PWM required'
Check ($source -match 'OUTPUT_OPEN_DRAIN') 'open-drain motor outputs required'
Check ($source -match 'speedPercent\s*=\s*30') 'default speed must be 30%'
Check ($source -match 'constrain\(value, 20L, 100L\)') 'SPD should clamp numeric duty to 20..100'
foreach ($pair in @('FL_IN1=25','FL_IN2=26','FR_IN1=32','FR_IN2=33','RL_IN1=18','RL_IN2=19','RR_IN1=16','RR_IN2=17','FL_ENC_A=34','FL_ENC_B=35','FR_ENC_A=36','FR_ENC_B=39','RL_ENC_A=13','RL_ENC_B=14','RR_ENC_A=23','RR_ENC_B=27')) {
    $parts = $pair.Split('=')
    Check ($source -match ('\b' + $parts[0] + '\s*=\s*' + $parts[1] + '\b')) "pin map $pair"
}
foreach ($pair in @('FL_INV=true','FR_INV=false','RL_INV=false','RR_INV=true')) {
    $parts = $pair.Split('=')
    Check ($source -match ('\b' + $parts[0] + '\s*=\s*' + $parts[1] + '\b')) "inversion $pair"
}
foreach ($wheel in @('FL','FR','RL','RR')) {
    foreach ($channel in @('A','B')) {
        $pin = "${wheel}_ENC_$channel"
        Check ($source -match "pinMode\($pin, INPUT\)") "$pin must be plain INPUT"
        Check ($source -match "attachInterrupt\(digitalPinToInterrupt\($pin\),\s*\w+,\s*CHANGE\)") "$pin CHANGE interrupt missing"
    }
}
Check (([regex]::Matches($source, 'attachInterrupt\(')).Count -eq 8) 'exactly 8 encoder interrupts expected'
foreach ($command in @('HELP','STATUS','SPD','STOP','ZERO','MAN','WHEEL','RAW','SELFTEST')) {
    Check ($source -match ('strcmp\([^\r\n]*"' + $command + '"')) "command $command missing"
}
foreach ($vector in @('FWD','BACK','CCW','CW','RIGHT','LEFT')) {
    Check ($source -match ('\{"' + $vector + '"')) "vector $vector missing"
}
Check ($source -match '\{"CCW",\s*\{-1,\s*\+1,\s*\+1,\s*-1\}\}') 'CCW vector remap incorrect'
Check ($source -match '\{"CW",\s*\{\+1,\s*-1,\s*-1,\s*\+1\}\}') 'CW vector remap incorrect'
Check ($source -match '\{"RIGHT",\s*\{\+1,\s*-1,\s*\+1,\s*-1\}\}') 'RIGHT vector remap incorrect'
Check ($source -match '\{"LEFT",\s*\{-1,\s*\+1,\s*-1,\s*\+1\}\}') 'LEFT vector remap incorrect'
Check ($source -match 'wheelNames\[WHEEL_COUNT\]\s*=\s*\{"FL",\s*"FR",\s*"RR",\s*"RL"\}') 'display labels must be FL,FR,RR,RL'
$table = [regex]::Match($source, 'const\s+int8_t\s+transition\[16\]\s*=\s*\{([^}]+)\}', 'Singleline')
if ($table.Success) {
    $actual = @($table.Groups[1].Value -split ',' | ForEach-Object { $_.Trim() })
    $expected = @('0','+1','-1','0', '-1','0','0','+1', '+1','0','0','-1', '0','-1','+1','0')
    Check ($actual.Count -eq $expected.Count) 'quadrature transition table must have 16 entries'
    if ($actual.Count -eq $expected.Count) {
        for ($index = 0; $index -lt $expected.Count; $index++) {
            Check ($actual[$index] -ceq $expected[$index]) "quadrature transition[$index] expected $($expected[$index]), got $($actual[$index])"
        }
    }
} else {
    Check $false 'quadrature transition table required'
}
Check ($source -match 'stopAll\(\);[\s\S]*?ERR,') 'invalid-command motor stop and ERR response required'
Check ($source -match 'strcmp\(command, "WHEEL"\)[\s\S]*?stopAll\(\)') 'WHEEL must stop all before starting one wheel'
Check ($source -match '250\b') 'telemetry interval must be 250 ms'
Check ($source -match 'digitalRead\(encPins\[i\]\.a\)' -and $source -match 'digitalRead\(encPins\[i\]\.b\)') 'RAW/TEL must read direct A and B'
$gui = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'robot_uart_debug_gui.py') -Raw
Check ($gui -match '\("CCW",\s*"CCW"\)' -and $gui -match '\("CW",\s*"CW"\)') 'CCW/CW labels and payloads must be swapped'
Check ($gui -match '\("RIGHT",\s*"RIGHT"\)' -and $gui -match '\("LEFT",\s*"LEFT"\)') 'RIGHT/LEFT labels and payloads must be swapped'
Check ($gui -match 'latest_telemetry' -and $gui -match '_render_telemetry' -and $gui -match 'while drained < 1000') 'GUI must retain and render latest telemetry snapshot'
$readings = [regex]::Match($source, 'void printReadings\(const char \*tag\)\s*\{([\s\S]*?)\n\}\s*\n\s*void printStatus\(')
Check $readings.Success 'printReadings must exist'
if ($readings.Success) {
    $body = $readings.Groups[1].Value
    Check ($body -match 'char\s+line\[\d+\]' -and $body -match 'snprintf\(') 'printReadings must assemble one bounded char line'
    Check ($body -match 'strcmp\(tag,\s*"TEL"\)[\s\S]*?Serial\.availableForWrite\(\)\s*<\s*(?:length|len)') 'TEL must skip frame if output capacity is less than full line'
    Check ($body -match 'Serial\.write\(' -and $body -notmatch 'Serial\.print(?:ln)?\(') 'printReadings must write one assembled line'
}
if ($errors.Count) {
    foreach ($errorMessage in $errors) { Write-Host "FAIL: $errorMessage" }
    exit 1
}
Write-Host 'PASS: UART debug firmware static contract (pins, PWM, commands, vectors, encoder IRQs, telemetry)'
