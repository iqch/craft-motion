param([ValidateSet('build','test','validate','publish')][string]$Mode = 'build')
$ErrorActionPreference = 'Continue'
$env:CARGO_TERM_COLOR = 'never'
Set-Location -LiteralPath (Join-Path $PSScriptRoot '../..') -ErrorAction Stop
$revision = (Get-Content -LiteralPath 'REVISION' -Raw -ErrorAction Stop).Trim()
if ($revision -notmatch '^CM-R[1-9][0-9]*$') { throw 'Invalid REVISION: expected CM-R followed by a positive integer.' }
$commitMessage = "Craft Motion $revision"
$revisionFiles = @(
    'Cargo.toml'
    'INTEGRATION.md'
    'README.md'
    'docs/armature.md'
    'docs/binding.md'
    'docs/build.md'
    'docs/changelog.md'
    'docs/dynamics.md'
    'docs/ik.md'
    'docs/muscles.md'
    'REVISION'
    'scripts/build/build.cmd'
    'scripts/build/check.cmd'
    'scripts/build/cargo-output.ps1'
    'src/armature.rs'
    'src/classic_ik.rs'
    'src/constraints.rs'
    'src/scene_skin.rs'
    'src/curves.rs'
    'src/geom.rs'
    'src/lib.rs'
    'src/pushup.rs'
    'src/pushup/viper.rs'
    'src/skin.rs'
    'src/skin_cache.rs'
    'src/skin_mush.rs'
    'src/skin_surface.rs'
    'src/skin_surface/harmonic.rs'
    'src/stable_ik.rs'
    'src/stable_ik/joint_dynamics.rs'
    'src/stable_ik/preference.rs'
    'src/stable_ik/response.rs'
    'src/weights.rs'
)
$started = Get-Date
$timer = [Diagnostics.Stopwatch]::StartNew()
$script:warnings = 0
$script:errors = 0
$rc = 1

function Invoke-CargoStep {
    param([string]$Label, [string[]]$Arguments)
    [Console]::WriteLine('--- ' + $Label + ' ---')
    [Console]::WriteLine('cargo ' + ($Arguments -join ' '))
    $stepTimer = [Diagnostics.Stopwatch]::StartNew()
    $previousWarnings = $script:warnings
    $previousErrors = $script:errors
    & $cargo.Source @Arguments 2>&1 | ForEach-Object {
        $line = $_.ToString()
        if ($line -match '^\s*warning(?:\[[^\]]+\])?:') { $script:warnings++ }
        if ($line -match '^\s*error(?:\[[^\]]+\])?:') { $script:errors++ }
        [Console]::WriteLine($line)
    }
    $stepRc = $LASTEXITCODE
    $stepTimer.Stop()
    $stepWarnings = $script:warnings - $previousWarnings
    $stepErrors = $script:errors - $previousErrors
    [Console]::WriteLine("Step finished: $Label; duration=$($stepTimer.Elapsed); warnings=$stepWarnings; errors=$stepErrors; cargo_exit=$stepRc")
    if ($stepRc -ne 0) { throw "$Label failed (cargo exit $stepRc)." }
    if ($stepWarnings -ne 0 -or $stepErrors -ne 0) { throw "$Label reported diagnostics; fix them before continuing." }
}


function Assert-StagedFiles {
    $staged = @(& $git.Source -c core.quotepath=false diff --cached --no-renames --name-only --)
    if ($LASTEXITCODE -ne 0) { throw 'Cannot inspect Git index.' }
    $unexpected = @($staged | Where-Object { $revisionFiles -cnotcontains $_ })
    if ($unexpected.Count -gt 0) { throw ('Unrelated staged files; review before publishing: ' + ($unexpected -join ', ')) }
}

function Assert-PublishContext {
    $repoRoot = & $git.Source rev-parse --show-toplevel
    if ($LASTEXITCODE -ne 0) { throw 'Not a Git repository.' }
    if ((Resolve-Path -LiteralPath $repoRoot -ErrorAction Stop).ProviderPath -ne (Get-Location).ProviderPath) { throw 'Run from the Craft Motion repository root.' }
    $currentBranch = & $git.Source symbolic-ref --quiet --short HEAD
    if ($LASTEXITCODE -ne 0 -or $currentBranch -ne $branch) { throw 'Detached HEAD or branch changed; publication stopped.' }
    foreach ($state in @('MERGE_HEAD','CHERRY_PICK_HEAD','REVERT_HEAD','rebase-merge','rebase-apply','sequencer')) {
        $statePath = & $git.Source rev-parse --git-path $state
        if ($LASTEXITCODE -ne 0) { throw 'Cannot inspect Git operation state.' }
        if (Test-Path -LiteralPath $statePath) { throw "Git operation in progress: $state" }
    }
    $pushUrls = @(& $git.Source remote get-url --push --all origin)
    if ($LASTEXITCODE -ne 0 -or $pushUrls.Count -ne 1 -or $pushUrls[0] -notmatch '^(?:https://github\.com/|git@github\.com:|ssh://git@github\.com/)iqch/craft-motion(?:\.git)?/?$') { throw 'origin must have one push URL for github.com/iqch/craft-motion.' }
    foreach ($path in $revisionFiles) {
        if (-not (Test-Path -LiteralPath $path -PathType Leaf)) { throw "Missing revision file: $path" }
    }
    Assert-StagedFiles
    $modified = @(& $git.Source -c core.quotepath=false diff --no-renames --name-only --)
    if ($LASTEXITCODE -ne 0) { throw 'Cannot inspect working tree.' }
    $unexpected = @($modified | Where-Object { $_ -ne '.gitignore' -and $revisionFiles -cnotcontains $_ })
    if ($unexpected.Count -gt 0) { throw ('Unrelated tracked edits; review before publishing: ' + ($unexpected -join ', ')) }
}

function Publish-Revision {
    Assert-PublishContext
    [Console]::WriteLine('--- COMMIT: validated revision files only ---')
    & $git.Source add -- @revisionFiles
    if ($LASTEXITCODE -ne 0) { throw 'git add failed.' }
    Assert-StagedFiles
    & $git.Source diff --cached --stat
    if ($LASTEXITCODE -ne 0) { throw 'git diff failed.' }
    & $git.Source diff --cached --quiet --
    $diffRc = $LASTEXITCODE
    if ($diffRc -eq 1) {
        & $git.Source commit -m $commitMessage
        if ($LASTEXITCODE -ne 0) { throw 'git commit failed; staged changes are retained.' }
    } elseif ($diffRc -eq 0) {
        [Console]::WriteLine('No revision changes to commit; will retry publication of current HEAD.')
    } else { throw 'Cannot determine staged changes.' }
    Assert-PublishContext
    $remaining = @(& $git.Source diff HEAD --name-only -- @revisionFiles)
    if ($LASTEXITCODE -ne 0 -or $remaining.Count -gt 0) { throw 'Revision files differ from HEAD after commit; refusing push.' }
    & $git.Source diff --cached --quiet --
    if ($LASTEXITCODE -ne 0) { throw 'Git index is not clean after commit; refusing push.' }
    $sha = & $git.Source rev-parse HEAD
    if ($LASTEXITCODE -ne 0) { throw 'Cannot identify publication commit.' }
    [Console]::WriteLine("--- PUSH: origin/$branch; commit=$sha ---")
    & $git.Source push --set-upstream --no-follow-tags origin "HEAD:refs/heads/$branch"
    if ($LASTEXITCODE -ne 0) { throw 'git push failed; local commit retained. Resolve the remote error and rerun scripts/build/build.cmd.' }
    [Console]::WriteLine("Published: $sha -> origin/$branch")
    & $git.Source status --short --branch
    if ($LASTEXITCODE -ne 0) { throw 'Cannot display Git status after successful push.' }
}

[Console]::WriteLine("Craft Motion $revision - $Mode")
[Console]::WriteLine('Started: ' + $started.ToString('yyyy-MM-dd HH:mm:ss zzz'))
try {
    $cargo = Get-Command cargo -CommandType Application -ErrorAction Stop
    if (-not $env:CARGO_BUILD_JOBS) { $env:CARGO_BUILD_JOBS = '4' }
    $env:CARGO_NET_OFFLINE = 'false'
    if (-not (Test-Path -LiteralPath 'Cargo.lock' -PathType Leaf)) {
        Invoke-CargoStep 'LOCK: first build' @('generate-lockfile')
    } else {
        # Resolve changed manifest entries while retaining compatible locked versions.
        Invoke-CargoStep 'LOCK: sync manifest' @('tree','--depth','0','-p','craft-motion')
    }
    Invoke-CargoStep 'UPDATE: craft-nurbs from GitHub' @('update','-p','craft-nurbs')
    $metadata = & $cargo.Source metadata --locked --format-version 1
    if ($LASTEXITCODE -ne 0) { throw 'Cannot inspect resolved dependencies.' }
    $graph = ($metadata -join [Environment]::NewLine) | ConvertFrom-Json -ErrorAction Stop
    $parent = $graph.resolve.nodes | Where-Object { $_.id -eq $graph.resolve.root }
    $cn = @($graph.packages | Where-Object { $_.name -eq 'craft-nurbs' -and $parent.dependencies -contains $_.id })
    if ($cn.Count -ne 1 -or $cn[0].source -notmatch '^git\+https://github\.com/iqch/craft-nurbs(?:\.git)?(?:\?branch=main)?#[0-9a-f]{40}$') {
        throw 'Expected craft-nurbs from GitHub. Check Cargo path and patch overrides.'
    }
    [Console]::WriteLine('Resolved craft-nurbs: ' + $cn[0].source)
    if ($Mode -eq 'publish') {
        $git = Get-Command git -CommandType Application -ErrorAction Stop
        & $git.Source ls-files --error-unmatch -- Cargo.lock *> $null
        if ($LASTEXITCODE -eq 0) { $revisionFiles += 'Cargo.lock' }
        else {
            & $git.Source check-ignore -q -- Cargo.lock
            if ($LASTEXITCODE -eq 1) { $revisionFiles += 'Cargo.lock' }
            elseif ($LASTEXITCODE -ne 0) { throw 'Cannot inspect Cargo.lock ignore rules.' }
        }
    }
    $product = '^(?:craft-)?(?:kineticcraft|kinetic-core|vectorcraft|anicraft|composecraft|photocraft)(?:-|$)'
    [Console]::WriteLine('--- BOUNDARY: inspect locked package identities ---')
    foreach ($line in Get-Content -LiteralPath 'Cargo.lock' -ErrorAction Stop) {
        if ($line -match '^name = "([^"]+)"' -and $Matches[1] -match $product) { throw "Product dependency is forbidden: $line" }
    }
    [Console]::WriteLine('No product package identities in Cargo.lock. Cargo --locked will validate the lock against manifests.')
    if ($Mode -eq 'publish') {
        $git = Get-Command git -CommandType Application -ErrorAction Stop
        $branch = & $git.Source symbolic-ref --quiet --short HEAD
        if ($LASTEXITCODE -ne 0) { throw 'Detached HEAD; select a branch before publication.' }
        if ($branch -cne 'main') { throw 'Craft Motion uses origin/main. Switch to main before publishing.' }
        Assert-PublishContext
    }
    if ($Mode -in @('test','validate','publish')) {
        Invoke-CargoStep 'CHECK 1/2: workspace tests' @('test','--locked','--workspace','--all-targets')
        Invoke-CargoStep 'CHECK 2/2: doctests' @('test','--locked','--workspace','--doc')
    }
    if ($Mode -in @('build','validate','publish')) {
        Invoke-CargoStep 'BUILD: optimized release' @('build','--locked','--workspace','--release')
    }
    if ($Mode -eq 'publish') {
        Publish-Revision
    } else {
        [Console]::WriteLine('Validation only; no stage, commit, push or tag.')
    }
    $rc = 0
} catch {
    [Console]::WriteLine('error: ' + $_.Exception.Message)
    $script:errors++
    $rc = 1
} finally {
    $timer.Stop()
    [Console]::WriteLine('Result: ' + $(if ($rc -eq 0) {'SUCCESS'} else {'FAILED'}))
    [Console]::WriteLine('Finished: ' + (Get-Date).ToString('yyyy-MM-dd HH:mm:ss zzz'))
    [Console]::WriteLine('Duration: ' + $timer.Elapsed.ToString())
    [Console]::WriteLine('Warning lines: ' + $script:warnings)
    [Console]::WriteLine('Error lines: ' + $script:errors)
    [Console]::WriteLine('exit_code=' + $rc)
}
exit $rc
