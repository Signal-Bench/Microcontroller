param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('I2C', 'SPI', 'DIO', 'CAN', 'UART')]
    [string]$Transport,

    [Parameter(Mandatory = $true)]
    [string]$Port,

    [string]$VariableName = 'SB_ACTIVE_TRANSPORT',

    [int]$BaudRate = 115200,

    [int]$ResponseTimeoutMs = 1000
)

$commandText = "$VariableName=$Transport"
$deadline = [DateTime]::UtcNow.AddMilliseconds($ResponseTimeoutMs)
$serialPort = [System.IO.Ports.SerialPort]::new($Port, $BaudRate, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$serialPort.NewLine = "`n"
$serialPort.ReadTimeout = 100
$serialPort.WriteTimeout = 1000

try {
    $serialPort.Open()
    $serialPort.DiscardInBuffer()
    $serialPort.DiscardOutBuffer()
    $serialPort.WriteLine($commandText)

    Set-Variable -Scope Global -Name $VariableName -Value $Transport
    Set-Item -Path "Env:$VariableName" -Value $Transport

    Write-Host "Sent: $commandText"
    while ([DateTime]::UtcNow -lt $deadline) {
        try {
            $response = $serialPort.ReadLine().Trim()
            if ($response.Length -gt 0) {
                Write-Host $response
            }
        } catch [System.TimeoutException] {
        }
    }
} finally {
    if ($serialPort.IsOpen) {
        $serialPort.Close()
    }
}
