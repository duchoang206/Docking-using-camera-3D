# Windows: chạy ứng dụng đo góc lệch. Bấm đúp start.bat là được, hoặc:
#   .\start.bat                       camera Intel RealSense
#   .\start.bat orbbec                camera Orbbec (oakd: Luxonis OAK-D; nhiều loại thì viết cách nhau)
#   .\start.bat -NoDocker             chạy thẳng trên Windows, không qua Docker
#   .\start.bat -NoBrowser            không mở trình duyệt
#
# Docker trên Windows không đọc được camera cắm USB, nên khi có Docker thì ứng dụng nằm trong container còn cửa sổ
# này đọc camera rồi chuyển hình vào (tools/camera_bridge.py). Không có Docker thì chạy thẳng, dùng y như nhau.
param(
    [Parameter(ValueFromRemainingArguments = $true)][string[]]$Camera = @("realsense"),
    [switch]$NoDocker,
    [switch]$NoBrowser
)
$ErrorActionPreference = "Stop"
[Console]::OutputEncoding = [Text.Encoding]::UTF8
Set-Location $PSScriptRoot
$port = if ($env:PORT) { $env:PORT } else { "8765" }
$url = "http://127.0.0.1:$port"
$packages = @{ realsense = "pyrealsense2==2.59.2.11152"; orbbec = "pyorbbecsdk2==2.1.3"; oakd = "depthai==3.13.0" }

function Stop-WithMessage($text) {
    Write-Host "[x] $text" -ForegroundColor Red
    exit 1
}

function Test-Docker {
    # Docker CLI ghi cảnh báo ra stderr; ở PowerShell 5 điều đó thành lỗi nếu không tắt Stop.
    $ErrorActionPreference = "SilentlyContinue"
    docker info 2>$null | Out-Null
    return $LASTEXITCODE -eq 0
}

function Start-Docker {
    if ($NoDocker -or -not (Get-Command docker -ErrorAction SilentlyContinue)) { return $false }
    if (Test-Docker) { return $true }
    $desktop = "$env:ProgramFiles\Docker\Docker\Docker Desktop.exe"
    if (-not (Test-Path $desktop)) { return $false }
    Write-Host "Đang mở Docker Desktop, chờ khoảng một phút..."
    Start-Process $desktop
    for ($k = 0; $k -lt 60; $k++) {
        Start-Sleep 3
        if (Test-Docker) { return $true }
    }
    Stop-WithMessage "Docker Desktop chưa sẵn sàng. Mở nó lên, chờ chạy xong rồi bấm lại start.bat."
}

function Install-Python {
    # Python riêng của ứng dụng trong thư mục .venv, không đụng tới Python sẵn có trên máy.
    if (-not (Get-Command uv -ErrorAction SilentlyContinue)) {
        $found = Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Links\uv.exe", "$HOME\.local\bin\uv.exe" -ErrorAction SilentlyContinue
        if (-not $found) {
            Write-Host "Cần cài uv (chương trình cài Python, khoảng 20 MB) bằng winget."
            if ((Read-Host "Cài bây giờ? [C/k]") -match "^[kKnN]") { Stop-WithMessage "Chưa có uv thì không đọc được camera." }
            winget install --id astral-sh.uv -e
            $found = Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Links\uv.exe" -ErrorAction SilentlyContinue
            if (-not $found) { Stop-WithMessage "Chưa cài được uv. Cài theo https://docs.astral.sh/uv rồi chạy lại." }
        }
        $env:Path = "$(Split-Path $found[0].FullName);$env:Path"
    }
    $python = "$PSScriptRoot\.venv\Scripts\python.exe"
    if (-not (Test-Path $python)) {
        Write-Host "Lần đầu chạy: đang tải Python và thư viện..."
        uv venv --quiet --python 3.12 .venv
        if ($LASTEXITCODE) { Stop-WithMessage "Không tạo được môi trường Python. Kiểm tra mạng rồi chạy lại." }
    }
    # Đã cài đủ thì uv trả lời ngay, không cần mạng.
    uv pip install --quiet --python $python -r requirements.txt
    if ($LASTEXITCODE) { Stop-WithMessage "Không cài được thư viện. Kiểm tra mạng rồi chạy lại." }
    foreach ($c in $Camera) {
        # SDK Orbbec kéo theo cả opencv, pygame... mà phần đọc depth không dùng tới.
        $extra = if ($c -eq "orbbec") { @("--no-deps") } else { @() }
        uv pip install --quiet --python $python @extra $packages[$c]
        if ($LASTEXITCODE) { Stop-WithMessage "Không cài được SDK của camera $c. Kiểm tra mạng rồi chạy lại." }
    }
    return $python
}

foreach ($c in $Camera) {
    if (-not $packages.ContainsKey($c)) { Stop-WithMessage "Không biết camera '$c'. Chọn: realsense, orbbec, oakd." }
}
$useDocker = Start-Docker
$python = Install-Python
$env:PYTHONPATH = "$PSScriptRoot\ros2_ws\src\camera3d_docking"
$env:PYTHONUTF8 = "1"
$env:CAMERAS = $Camera -join " "
$env:OPENBLAS_NUM_THREADS = "1"
if ($env:BIND) { $env:HOST = $env:BIND }                           # BIND=0.0.0.0: máy khác trong mạng mở được
if (-not $env:DATA_DIR) { $env:DATA_DIR = "$HOME\do-goc-lech" }    # hai cách chạy dùng chung vật đã khai báo
New-Item -ItemType Directory -Force $env:DATA_DIR | Out-Null

if (-not $useDocker) {
    if (-not $NoDocker) {
        Write-Host "Máy chưa có Docker Desktop nên ứng dụng chạy thẳng trên Windows."
        Write-Host "Muốn chạy trong Docker: winget install Docker.DockerDesktop, khởi động lại máy, rồi bấm lại start.bat."
    }
    $open = if ($NoBrowser) { @() } else { @("--open") }
    & $python -m camera3d_docking.app --port $port @open
    exit $LASTEXITCODE
}

$env:CAMERAS = "none"                                              # hình do cửa sổ này gửi vào, image khỏi cần SDK
$files = @("-f", "compose.yaml")
if ($env:ODOM_PORT) { $files += "-f", "compose.robot.yaml" }       # robot gửi odometry và gọi mã vật qua cổng UDP này
docker compose @files up -d --build --wait
$env:CAMERAS = $Camera -join " "
if ($LASTEXITCODE) { Stop-WithMessage "Không khởi động được container. Xem lỗi ở trên, hoặc chạy: docker compose logs" }
Write-Host "`nỨng dụng đang chạy trong Docker: $url"
Write-Host "Để cửa sổ này mở, nó đang đọc camera. Tắt hẳn ứng dụng: docker compose stop`n"
if (-not $NoBrowser) { Start-Process $url }
& $python -m camera3d_docking.tools.camera_bridge --url $url
exit $LASTEXITCODE
