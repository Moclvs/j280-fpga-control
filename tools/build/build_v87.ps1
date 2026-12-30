<# Fresh, staged Gowin build. No programming or hardware access. #>
param(
    [string]$GowinHome=$env:GOWIN_HOME,
    [string]$BuildRoot,
    [ValidateRange(0,4)][int]$PlaceOption=2,
    [ValidateRange(0,2)][int]$RouteOption=1,
    [switch]$BuildOnly,
    [switch]$StageOnly
)
$ErrorActionPreference='Stop'
$repo=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$version=(Get-Content -LiteralPath (Join-Path $repo 'VERSION') -Raw).Trim().ToLowerInvariant()
if ($version -notmatch '^v[0-9]+$') { throw 'VERSION must contain v followed by digits.' }
if (-not $BuildRoot) { $BuildRoot=Join-Path (Split-Path $repo -Parent) 'j280-builds' }
if (-not $GowinHome -and -not $StageOnly) {
    $tool=Get-Command gw_sh.exe -ErrorAction SilentlyContinue
    if (-not $tool) { throw 'Set GOWIN_HOME or supply -GowinHome to locate Gowin EDA.' }
    $GowinHome=Split-Path (Split-Path (Split-Path $tool.Source))
}
$gwsh=if ($GowinHome) { Join-Path $GowinHome 'IDE/bin/gw_sh.exe' }
if (-not $StageOnly -and -not (Test-Path -LiteralPath $gwsh -PathType Leaf)) { throw "Gowin missing: $gwsh" }
$stamp=[DateTimeOffset]::UtcNow.ToString('yyyyMMdd_HHmmss_fff')
$buildDir=[IO.Path]::GetFullPath((Join-Path $BuildRoot $stamp))
if ($buildDir -match '[^\x20-\x7e]|\s') { throw 'Gowin build path must be ASCII without spaces.' }
if ($buildDir.StartsWith($repo + [IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase)) {
    throw 'BuildRoot must be outside the repository.'
}
if (Test-Path -LiteralPath $buildDir) { throw 'Build directory already exists; a fresh directory is required.' }
New-Item -ItemType Directory -Path $buildDir | Out-Null
$inputMap=[ordered]@{}
function Add-BuildInput([string]$Path,[string]$Role,[bool]$Stage=$true) {
    $source=(Resolve-Path -LiteralPath $Path).Path
    if (-not $source.StartsWith($repo + [IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase)) {
        throw "Build input escaped repository: $source"
    }
    $relative=$source.Substring($repo.Length+1).Replace('\','/')
    if ($inputMap.Contains($relative)) { return }
    $sourceHash=(Get-FileHash -LiteralPath $source -Algorithm SHA256).Hash
    $stagedRelative=$null
    if ($Stage) {
        $destination=Join-Path $buildDir $relative
        New-Item -ItemType Directory -Path ([IO.Path]::GetDirectoryName($destination)) -Force | Out-Null
        Copy-Item -LiteralPath $source -Destination $destination
        if ((Get-FileHash -LiteralPath $destination -Algorithm SHA256).Hash -ne $sourceHash) {
            throw "Staged input hash mismatch: $relative"
        }
        $stagedRelative=$relative
    }
    $inputMap[$relative]=[ordered]@{Path=$relative;Role=$Role;SHA256=$sourceHash;StagedPath=$stagedRelative}
}
$gprj=Join-Path $repo 'projects/V50/V50.gprj'
[xml]$projectXml=Get-Content -LiteralPath $gprj -Raw
if ($projectXml.Project.Device.pn -ne 'GW2A-LV55PG484C8/I7') { throw 'Unexpected project device.' }
Add-BuildInput $gprj 'project'
$projectSource=Split-Path -Parent $gprj
$activeCst=@($projectXml.Project.FileList.File | Where-Object { $_.enable -ne '0' -and $_.type -eq 'file.cst' })
if ($activeCst.Count -ne 1) { throw 'Expected exactly one active CST file.' }
foreach ($entry in $projectXml.Project.FileList.File) {
    if ($entry.enable -eq '0') { continue }
    Add-BuildInput (Join-Path $projectSource ([string]$entry.path)) ('gprj:'+[string]$entry.type)
}
# Resolve the literal include files and the memory resources named by ui61_paths.vh.
$includes=@()
foreach ($entry in @($inputMap.Values)) {
    if ($entry.Path -notmatch '\.v$') { continue }
    $content=Get-Content -LiteralPath (Join-Path $repo $entry.Path) -Raw
    foreach ($match in [regex]::Matches($content,'`include\s+"([^"]+)"')) {
        $include=Join-Path (Split-Path -Parent (Join-Path $repo $entry.Path)) $match.Groups[1].Value
        $includes+=$include
    }
}
foreach ($include in $includes) { Add-BuildInput $include 'verilog-include' }
$pathsFile=Join-Path $projectSource 'src/ui61/ui61_paths.vh'
$pathsText=Get-Content -LiteralPath $pathsFile -Raw
foreach ($match in [regex]::Matches($pathsText,'`define\s+\w+\s+"([^"]+\.hex)"')) {
    Add-BuildInput (Join-Path $projectSource $match.Groups[1].Value) 'memory-resource'
}
# Keep generator inputs in the provenance manifest, outside the synthesis file list.
foreach ($relative in @('VERSION','tools/v50/encoder_scale79.py','tools/v50/generate_ordinary79.py','tools/v50/ordinary79.json','tools/v50/trajectory78.json','tools/v50/generate_trajectory78.py','tools/v50/reference78_model.py','tools/v50/gen_params.py','tools/v50/rip_model.py',
                       'tools/v50/rip_core.tmpl.v','tools/v50/emit_rtl.py','tools/ui61/ui61_gen.py',
                       'tools/v50/balance69_model.py','tools/v50/capture69_model.py',
                       'tools/v50/design69.py','tools/v50/design69.json','tools/v50/generate69.py','tools/v50/coeff69.json',
                       'tools/v50/generate_capture69.py','tools/v50/capture_brake69_reference.py','tools/v50/capture69_lut.json',
                       'tools/v50/gain72.json','tools/v50/generate_gain72.py',
                       'tools/v50/tracking74.json','tools/v50/design_tracking74.json','tools/v50/generate_tracking74.py',
                       'tools/v50/tracking76.json','tools/v50/design_tracking76.json','tools/v50/generate_tracking76.py')) {
    Add-BuildInput (Join-Path $repo $relative) 'generation-input' $false
}
Add-BuildInput $PSCommandPath 'build-recipe' $false
$manifest=[ordered]@{Version=$version;CreatedUtc=[DateTimeOffset]::UtcNow.ToString('o');
    SourceRoot=$repo;BuildDirectory=$buildDir;FreshStage=$true;Inputs=@($inputMap.Values)}
$manifestPath=Join-Path $buildDir 'sources.json'
$manifest | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath $manifestPath -Encoding utf8
$project=Join-Path $buildDir 'projects/V50'
$fs=Join-Path $project 'impl/pnr/V50.fs'
if (Test-Path -LiteralPath (Join-Path $project 'impl')) { throw 'Fresh stage unexpectedly contains old implementation products.' }
if ($StageOnly) {
    [ordered]@{Version=$version;StageOnly=$true;BuildDirectory=$buildDir;Sources=$manifestPath;InputCount=$inputMap.Count} | ConvertTo-Json
    return
}
$script=@'
if {[catch {
    open_project V50.gprj
    set_option -top_module top
    set_option -use_sspi_as_gpio 1
    set_option -bit_security 0
    set_option -place_option @PLACE@
    set_option -route_option @ROUTE@
    run all
} message]} {
    puts "BUILD_FAILED: $message"
    exit 1
}
puts "BUILD_FINISHED"
exit 0
'@
$script=$script.Replace('@PLACE@',[string]$PlaceOption).Replace('@ROUTE@',[string]$RouteOption)
$log=Join-Path $buildDir 'build.log'
$buildStarted=[DateTimeOffset]::UtcNow
Write-Output "BUILD_STARTED $buildDir"
Push-Location -LiteralPath $project
try { $script | & $gwsh *> $log; $buildExit=$LASTEXITCODE } finally { Pop-Location }
if ($buildExit -ne 0 -or -not (Test-Path -LiteralPath $fs -PathType Leaf)) {
    Get-Content -LiteralPath $log -Tail 30
    throw "Build failed; see $log"
}
$logText=Get-Content -LiteralPath $log -Raw
if ($logText -notmatch 'BUILD_FINISHED' -or $logText -match 'BUILD_FAILED:') { throw "Build completion not confirmed: $log" }
if ((Get-Item -LiteralPath $fs).LastWriteTimeUtc -lt $buildStarted.UtcDateTime) { throw 'Bitstream predates this build.' }
$timing=Get-Content -LiteralPath (Join-Path $project 'impl/pnr/V50_tr_content.html') -Raw
$counts=[regex]::Matches($timing,'Numbers of (Setup|Hold) Violated Endpoints</td>\s*<td>(\d+)</td>')
if ($counts.Count -ne 2) { throw 'Cannot verify timing endpoint totals.' }
foreach ($count in $counts) { if ([int]$count.Groups[2].Value -ne 0) { throw "Timing failed: $($count.Value)" } }
$pinSection=$false
$pinCount=0
foreach ($line in Get-Content -LiteralPath (Join-Path $project 'impl/pnr/V50.rpt.txt')) {
    if ($line -match '^7\. Pinout by Port Name') { $pinSection=$true; continue }
    if ($line -match '^8\. All Package Pins') { break }
    if ($pinSection -and $line.Contains('|')) {
        $columns=$line.Split('|') | ForEach-Object { $_.Trim() }
        if ($columns.Count -gt 4 -and $columns[4] -in @('in','out','inout')) {
            $pinCount++
            if ($columns[3] -ne 'Y') { throw "Unconstrained port $($columns[0])" }
        }
    }
}
if ($pinCount -eq 0) { throw 'Cannot verify the pinout report.' }
# Publishing results for a source tree that changed during synthesis would be misleading.
foreach ($entry in $inputMap.Values) {
    if ((Get-FileHash -LiteralPath (Join-Path $repo $entry.Path) -Algorithm SHA256).Hash -ne $entry.SHA256) {
        throw "Source changed during build: $($entry.Path). The staged result remains at $buildDir; rebuild before using it."
    }
}
$result=[ordered]@{Version=$version;BuildDirectory=$buildDir;Bitstream=$fs;
    SHA256=(Get-FileHash -LiteralPath $fs -Algorithm SHA256).Hash;SetupViolations=0;HoldViolations=0;ConstrainedPorts=$pinCount;
    PlaceOption=$PlaceOption;RouteOption=$RouteOption;Gowin=$gwsh;FreshStage=$true;SourceManifest=$manifestPath;SourceManifestSHA256=(Get-FileHash -LiteralPath $manifestPath -Algorithm SHA256).Hash;
    StartedUtc=$buildStarted.ToString('o');FinishedUtc=[DateTimeOffset]::UtcNow.ToString('o');Programmed=$false}
$resultPath=Join-Path $buildDir 'result.json'
$result | ConvertTo-Json | Set-Content -LiteralPath $resultPath -Encoding utf8
if ($BuildOnly) { $result | ConvertTo-Json; return }
$reportDir=Join-Path $repo ('docs/reports/'+$version)
New-Item -ItemType Directory -Path $reportDir -Force | Out-Null
Copy-Item -LiteralPath $resultPath -Destination (Join-Path $reportDir 'build_result.json')
Copy-Item -LiteralPath $manifestPath -Destination (Join-Path $reportDir 'sources.json')
foreach ($name in @('V50.rpt.html','V50.pin.html','V50_tr_content.html')) {
    Copy-Item -LiteralPath (Join-Path $project "impl/pnr/$name") -Destination $reportDir
}
$result | ConvertTo-Json
