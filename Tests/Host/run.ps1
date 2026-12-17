param([string]$Compiler = 'gcc', [string]$Python)
# The optional Python interpreter must already have NumPy and SciPy.
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
$outputDir = Join-Path $PSScriptRoot 'build'
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
Push-Location -LiteralPath $projectRoot
try {
    $cFlags = @('-std=c11','-Wall','-Wextra','-Werror','-pedantic','-UNDEBUG')
    $arguments = $cFlags + @(
        '-DAPP_GNSS_DMA_ENABLED=0',
        '-ICommon/Inc','-IModules/GNSS','-IModules/CAN','-IModules/VSS',
        'Tests/Host/test_modules.c','Modules/GNSS/nmea_parser.c','Modules/GNSS/gnss.c',
        'Modules/CAN/can_protocol.c','Modules/VSS/vss.c','-lm','-o',
        (Join-Path $outputDir 'test_modules.exe'))
    & $Compiler @arguments
    if ($LASTEXITCODE -ne 0) { throw 'Host compilation failed' }
    & (Join-Path $outputDir 'test_modules.exe')
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed' }

    $filterSources = @('-ICommon/Inc','-IModules/Filters',
        'Modules/Filters/biquad.c','Modules/Filters/butterworth.c')
    foreach ($profile in 'NORMAL','RESEARCH') {
        $filterExe = Join-Path $outputDir "test_filters_$profile.exe"
        $arguments = $cFlags + $filterSources + @(
            "-DAPP_FILTER_PROFILE=APP_FILTER_PROFILE_$profile",
            'Tests/Host/test_filters.c','-lm','-o',$filterExe)
        & $Compiler @arguments
        if ($LASTEXITCODE -ne 0) { throw "Filter compilation failed ($profile)" }
        & $filterExe
        if ($LASTEXITCODE -ne 0) { throw "Filter C tests failed ($profile)" }
    }
    foreach ($profile in 'NORMAL','FALLBACK') {
        $pipelineExe = Join-Path $outputDir "test_pipeline_$profile.exe"
        $arguments = $cFlags + $filterSources + @(
            "-DAPP_FILTER_PROFILE=APP_FILTER_PROFILE_$profile",
            '-DAPP_SENSOR_PIPELINE_ENABLED=1','-DAPP_I2C_FAST_MODE=1','-DAPP_CAN_V2_ENABLED=1',
            '-IApplication/Inc','-IModules/Calibration','-IModules/CAN','-IModules/Telemetry',
            'Tests/Host/test_pipeline.c','Application/Src/sensor_pipeline.c',
            'Modules/Calibration/calibration.c','Modules/CAN/can_protocol.c',
            'Modules/CAN/can_protocol_v2.c','Modules/Telemetry/log_protocol.c',
            '-lm','-o',$pipelineExe)
        & $Compiler @arguments
        if ($LASTEXITCODE -ne 0) { throw "Pipeline compilation failed ($profile)" }
        & $pipelineExe
        if ($LASTEXITCODE -ne 0) { throw "Pipeline tests failed ($profile)" }
    }

    if ($Python) {
        $filterLibrary = Join-Path $outputDir 'test_filters.dll'
        $arguments = $cFlags + $filterSources + @('-shared','-lm','-o',$filterLibrary)
        & $Compiler @arguments
        if ($LASTEXITCODE -ne 0) { throw 'Filter test library compilation failed' }
        & $Python 'Tests/Host/test_filters_scipy.py' $filterLibrary
        if ($LASTEXITCODE -ne 0) { throw 'SciPy reference tests failed' }
        & $Python '-B' 'Tests/Host/test_signal_tools.py'
        if ($LASTEXITCODE -ne 0) { throw 'Signal analysis tool tests failed' }
    }
} finally { Pop-Location }
