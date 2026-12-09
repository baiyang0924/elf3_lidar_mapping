$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Set-Location -LiteralPath $root
if (Test-Path .env) {
    foreach ($line in Get-Content -Encoding utf8 .env) {
        if ($line -match '^([A-Z][A-Z0-9_]*)=(.*)$') {
            [Environment]::SetEnvironmentVariable($Matches[1],$Matches[2].Trim().Trim('"').Trim("'"),'Process')
        }
    }
}
$outDir=Join-Path $root 'evidence/private'
New-Item -ItemType Directory -Force $outDir | Out-Null
function Log-Route($msg) { $msg | Tee-Object -FilePath (Join-Path $outDir 'deployment.txt') -Append }
if ($env:ELF3_SSH_HOST -and $env:ELF3_SSH_USER -and $env:ELF3_SSH_KEY) {
    if ($env:ELF3_SSH_HOST -notmatch '^[a-zA-Z0-9][a-zA-Z0-9.-]*$' -or $env:ELF3_SSH_USER -notmatch '^[a-zA-Z_][a-zA-Z0-9_-]*$') { throw 'SSH 配置格式无效' }
    $target="$($env:ELF3_SSH_USER)@$($env:ELF3_SSH_HOST)"
    $opts=@('-o','BatchMode=yes','-o','ConnectTimeout=5','-o','StrictHostKeyChecking=yes','-i',$env:ELF3_SSH_KEY)
    & ssh @opts $target 'test -r /opt/ros/humble/setup.bash'
    if ($LASTEXITCODE -eq 0) {
        $remote=(& ssh @opts $target 'mktemp -d elf3-map-XXXXXXXX').Trim()
        if ($LASTEXITCODE -ne 0 -or $remote -notmatch '^elf3-map-[a-zA-Z0-9]+$') { throw '未能创建隔离目录' }
        $archive=Join-Path $outDir 'source.tar'
        git archive --format=tar --output=$archive HEAD
        if ($LASTEXITCODE) { throw '归档失败' }
        & scp @opts $archive "${target}:$remote/source.tar"
        if ($LASTEXITCODE) { throw '传输失败' }
        & ssh @opts $target "cd $remote && tar xf source.tar && bash scripts/build.sh"
        if ($LASTEXITCODE) { throw '真机编译失败' }
        & ssh @opts $target "cd $remote && ROS_DOMAIN_ID=$([int]$env:ROS_DOMAIN_ID) bash scripts/inventory.sh"
        if ($LASTEXITCODE) { throw '真机核查失败' }
        & scp @opts "${target}:$remote/docs/environment.md" (Join-Path $root 'docs/environment.md')
        if ($LASTEXITCODE) { throw '接口表回传失败' }
        Log-Route "A · 已部署到独立目录 $remote"; return
    }
    Log-Route 'A · SSH 或 Humble 环境不可用'
}
if (Get-Command wsl -ErrorAction SilentlyContinue) {
    $distro=$env:ELF3_WSL_DISTRO
    if (-not $distro) { $distro='Ubuntu-22.04' }
    & wsl -d $distro -- bash -lc 'test -r /opt/ros/humble/setup.bash' *> $null
    if ($LASTEXITCODE -eq 0) {
        & wsl -d $distro -- bash scripts/build.sh
        if ($LASTEXITCODE) { throw 'WSL 编译失败' }
        & wsl -d $distro -- bash scripts/replay_test.sh
        if ($LASTEXITCODE) { throw '回放测试失败' }
        Log-Route 'B · WSL 已验证；SSH 可用后重跑以部署源代码'; return
    }
}
if (Get-Command docker -ErrorAction SilentlyContinue) {
    & docker info *> $null
    if ($LASTEXITCODE -eq 0) {
        & docker build --target demo -t elf3-map:humble .
        if ($LASTEXITCODE) { throw 'Docker 构建失败' }
        Log-Route 'C · Docker 合成测试通过'; return
    }
}
Log-Route 'C · 本机离线合成验证'
if (-not (Test-Path '.venv/Scripts/python.exe')) {
    & py -3.10 -m venv .venv
    if ($LASTEXITCODE) { throw '需要 Python 3.10' }
}
& .venv/Scripts/python -m pip install -r requirements.txt
if ($LASTEXITCODE) { throw '依赖安装失败' }
& .venv/Scripts/python -m pytest -q
if ($LASTEXITCODE) { throw '合成测试失败' }
& .venv/Scripts/python scripts/benchmark.py
if ($LASTEXITCODE) { throw '合成基准失败' }
