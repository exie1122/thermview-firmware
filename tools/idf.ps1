# Run idf.py for senxorESP32S3 at below-normal priority. usage: idf.ps1 <idf.py args...>
# Needs ESP-IDF v5.4 (built with v5.4.4): set IDF_PATH to its folder. If export.ps1 picks the
# wrong Python, set IDF_PYTHON_DIR to the folder of the Python that ESP-IDF was installed with.
$ErrorActionPreference = 'Continue'
(Get-Process -Id $PID).PriorityClass = 'BelowNormal'
if (-not $env:IDF_PATH) { Write-Error "Set IDF_PATH to your ESP-IDF v5.4 folder first."; exit 1 }
if ($env:IDF_PYTHON_DIR) { $env:PATH = "$env:IDF_PYTHON_DIR;$env:IDF_PYTHON_DIR\Scripts;" + $env:PATH }
. "$env:IDF_PATH\export.ps1" | Out-Null
Set-Location "$PSScriptRoot\..\senxorESP32S3"
idf.py @args
exit $LASTEXITCODE
