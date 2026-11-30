param(
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ServerArgs
)

$ErrorActionPreference = "Stop"

$AppRoot = Split-Path -Parent $PSScriptRoot
Set-Location $AppRoot

function Test-Python3([string]$Cmd, [string[]]$PrefixArgs = @()) {
    try {
        $ver = & $Cmd @PrefixArgs -c "import sys; print(sys.version_info[0])" 2>$null
        return ($LASTEXITCODE -eq 0 -and $ver.Trim() -eq "3")
    } catch {
        return $false
    }
}

function Test-Packages([string]$PyExe, [string[]]$PrefixArgs = @()) {
    try {
        & $PyExe @PrefixArgs -c "import cv2, numpy" 2>$null
        return ($LASTEXITCODE -eq 0)
    } catch {
        return $false
    }
}

function Install-Packages([string]$PyExe) {
    Write-Host "[RVC] Installing opencv-python and numpy..." -ForegroundColor Cyan
    & $PyExe -m pip install --upgrade pip 2>$null | Out-Null
    & $PyExe -m pip install opencv-python numpy
    if ($LASTEXITCODE -ne 0) {
        Write-Host "[RVC] Retrying with Tsinghua PyPI mirror..." -ForegroundColor Yellow
        & $PyExe -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple opencv-python numpy
    }
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to install opencv-python and numpy via pip."
    }
}

function Ensure-PortablePython {
    $PyDir = Join-Path $AppRoot ".python"
    $PyExe = Join-Path $PyDir "python.exe"
    if (Test-Path $PyExe) {
        return $PyExe
    }

    Write-Host "[RVC] System Python 3 not found. Downloading portable Python 3.11.9..." -ForegroundColor Cyan
    New-Item -ItemType Directory -Force -Path $PyDir | Out-Null
    $ZipPath = Join-Path $PyDir "python-embed.zip"
    $GetPipPath = Join-Path $PyDir "get-pip.py"

    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
    $PyUrls = @(
        "https://mirrors.huaweicloud.com/python/3.11.9/python-3.11.9-embed-amd64.zip",
        "https://www.python.org/ftp/python/3.11.9/python-3.11.9-embed-amd64.zip"
    )
    $downloaded = $false
    foreach ($u in $PyUrls) {
        try {
            Write-Host "[RVC] Downloading from $u ..."
            Invoke-WebRequest -Uri $u -OutFile $ZipPath -UseBasicParsing -TimeoutSec 60
            $downloaded = $true
            break
        } catch {
            Write-Host "[RVC] Download failed from $u, trying next mirror..." -ForegroundColor Yellow
        }
    }
    if (-not $downloaded) {
        throw "Could not download portable Python 3.11.9. Please check your network or install Python 3 manually."
    }

    Expand-Archive -Path $ZipPath -DestinationPath $PyDir -Force
    Remove-Item $ZipPath -Force -ErrorAction SilentlyContinue

    # Enable site-packages in python311._pth so pip and installed packages work
    $PthFile = Join-Path $PyDir "python311._pth"
    if (Test-Path $PthFile) {
        $pth = Get-Content $PthFile -Raw
        $pth = $pth -replace "#import site", "import site"
        Set-Content -Path $PthFile -Value $pth -Encoding ASCII
    }

    Write-Host "[RVC] Bootstrapping pip..." -ForegroundColor Cyan
    $PipUrls = @(
        "https://bootstrap.pypa.io/get-pip.py",
        "https://mirrors.aliyun.com/pypi/get-pip.py"
    )
    $pipDownloaded = $false
    foreach ($u in $PipUrls) {
        try {
            Invoke-WebRequest -Uri $u -OutFile $GetPipPath -UseBasicParsing -TimeoutSec 60
            $pipDownloaded = $true
            break
        } catch {}
    }
    if (-not $pipDownloaded) {
        throw "Could not download get-pip.py."
    }

    & $PyExe $GetPipPath --no-warn-script-location
    if ($LASTEXITCODE -ne 0) {
        & $PyExe $GetPipPath --no-warn-script-location -i https://pypi.tuna.tsinghua.edu.cn/simple
    }
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to bootstrap pip in portable Python."
    }
    Remove-Item $GetPipPath -Force -ErrorAction SilentlyContinue
    return $PyExe
}

$VenvPy = Join-Path $AppRoot ".venv\Scripts\python.exe"
$PortablePy = Join-Path $AppRoot ".python\python.exe"
$TargetPy = $null

if (Test-Path $VenvPy) {
    $TargetPy = $VenvPy
} elseif (Test-Path $PortablePy) {
    $TargetPy = $PortablePy
} else {
    $SysCmd = $null
    $SysArgs = @()
    if ((Get-Command python -ErrorAction SilentlyContinue) -and (Test-Python3 "python")) {
        $SysCmd = "python"
    } elseif ((Get-Command py -ErrorAction SilentlyContinue) -and (Test-Python3 "py" @("-3"))) {
        $SysCmd = "py"
        $SysArgs = @("-3")
    }

    if ($SysCmd) {
        if (Test-Packages $SysCmd $SysArgs) {
            $TargetPy = $SysCmd
        } else {
            Write-Host "[RVC] Creating local virtual environment (.venv)..." -ForegroundColor Cyan
            & $SysCmd @SysArgs -m venv (Join-Path $AppRoot ".venv")
            if (Test-Path $VenvPy) {
                $TargetPy = $VenvPy
            } else {
                $TargetPy = $SysCmd
            }
        }
    } else {
        $TargetPy = Ensure-PortablePython
    }
}

if (-not (Test-Packages $TargetPy $(if ($TargetPy -eq "py") { @("-3") } else { @() }))) {
    if ($TargetPy -eq "py") {
        & py -3 -m pip install opencv-python numpy
    } else {
        Install-Packages $TargetPy
    }
}

if (-not (Test-Packages $TargetPy $(if ($TargetPy -eq "py") { @("-3") } else { @() }))) {
    throw "OpenCV (cv2) or numpy is still unavailable after installation."
}

Write-Host "[RVC] Environment ready ($TargetPy). Starting server..." -ForegroundColor Green
if ($TargetPy -eq "py") {
    & py -3 (Join-Path $AppRoot "backend\server.py") @ServerArgs
} else {
    & $TargetPy (Join-Path $AppRoot "backend\server.py") @ServerArgs
}
exit $LASTEXITCODE
