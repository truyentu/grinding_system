[CmdletBinding()]
param(
    [ValidateSet("M0", "M1", "M2", "M3", "M4", "M5", "M6", "M7", "M8", "M9", "M10", "M11", "M12", "M13", "M14", "M15", "M16", "M17", "M18", "M19", "All")]
    [string]$Milestone = "M0",
    [string]$StudioRoot = "",
    [switch]$CheckGitCleanOutsideStudio
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($StudioRoot)) {
    $StudioRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
} else {
    if (Test-Path -LiteralPath $StudioRoot) {
        $StudioRoot = (Resolve-Path -LiteralPath $StudioRoot).Path
    }
}

$script:Failures = New-Object System.Collections.Generic.List[string]
$script:Passes = New-Object System.Collections.Generic.List[string]

function Add-Pass {
    param([string]$Message)
    $script:Passes.Add($Message) | Out-Null
    Write-Host "[PASS] $Message" -ForegroundColor Green
}

function Add-Fail {
    param([string]$Message)
    $script:Failures.Add($Message) | Out-Null
    Write-Host "[FAIL] $Message" -ForegroundColor Red
}

function Assert-NonEmptyFile {
    param([string]$RelativePath)
    $fullPath = Join-Path $StudioRoot $RelativePath
    if (-not (Test-Path -LiteralPath $fullPath -PathType Leaf)) {
        Add-Fail "Missing required file: $RelativePath"
        return $null
    }
    $item = Get-Item -LiteralPath $fullPath
    if ($item.Length -le 0) {
        Add-Fail "File is empty: $RelativePath"
        return $null
    }
    Add-Pass "Exists and non-empty: $RelativePath"
    return $fullPath
}

function Assert-FileContainsTokens {
    param(
        [string]$RelativePath,
        [string[]]$Tokens
    )
    $fullPath = Assert-NonEmptyFile -RelativePath $RelativePath
    if ($null -eq $fullPath) {
        return
    }
    $raw = Get-Content -LiteralPath $fullPath -Raw -Encoding UTF8
    foreach ($token in $Tokens) {
        if ($raw.IndexOf($token, [System.StringComparison]::Ordinal) -lt 0) {
            Add-Fail "Token '$token' missing in $RelativePath"
        } else {
            Add-Pass "Token '$token' present in $RelativePath"
        }
    }
}

function Assert-JsonContainsValues {
    param(
        [object]$Collection,
        [string[]]$ExpectedValues,
        [string]$ContextLabel
    )
    if ($null -eq $Collection) {
        Add-Fail "Missing collection for $ContextLabel"
        return
    }
    $items = @($Collection)
    foreach ($val in $ExpectedValues) {
        if ($items -contains $val) {
            Add-Pass "${ContextLabel} includes '$val'"
        } else {
            Add-Fail "${ContextLabel} missing '$val'"
        }
    }
}

function Assert-ObjectHasProperties {
    param(
        [object]$Obj,
        [string[]]$PropertyNames,
        [string]$ContextLabel
    )
    if ($null -eq $Obj) {
        Add-Fail "Missing object for $ContextLabel"
        return
    }
    $existing = @($Obj.PSObject.Properties | ForEach-Object { $_.Name })
    foreach ($prop in $PropertyNames) {
        if ($existing -contains $prop) {
            Add-Pass "${ContextLabel} defines property '$prop'"
        } else {
            Add-Fail "${ContextLabel} missing property '$prop'"
        }
    }
}

function Get-SafePropertyValue {
    param(
        [object]$Obj,
        [string]$PropertyName
    )
    if ($null -eq $Obj) {
        return $null
    }
    $prop = $Obj.PSObject.Properties[$PropertyName]
    if ($null -eq $prop) {
        return $null
    }
    return $prop.Value
}

function Get-SafeNestedProperty {
    param(
        [object]$Obj,
        [string[]]$Path
    )
    $current = $Obj
    foreach ($segment in $Path) {
        if ($null -eq $current) {
            return $null
        }
        $current = Get-SafePropertyValue -Obj $current -PropertyName $segment
    }
    return $current
}

function Collect-JsonSchemaRefs {
    param(
        [object]$Node,
        [string]$CurrentPath,
        [System.Collections.Generic.List[object]]$Results
    )
    if ($null -eq $Node) {
        return
    }
    if ($Node -is [System.Array]) {
        for ($i = 0; $i -lt $Node.Length; $i++) {
            Collect-JsonSchemaRefs -Node $Node[$i] -CurrentPath "${CurrentPath}[$i]" -Results $Results
        }
        return
    }
    if ($Node -is [System.Management.Automation.PSCustomObject]) {
        foreach ($prop in $Node.PSObject.Properties) {
            $childPath = "${CurrentPath}.$($prop.Name)"
            if ($prop.Name -eq '$ref' -and ($prop.Value -is [string])) {
                $Results.Add([PSCustomObject]@{
                    Path = $CurrentPath
                    Ref  = $prop.Value
                }) | Out-Null
            } else {
                Collect-JsonSchemaRefs -Node $prop.Value -CurrentPath $childPath -Results $Results
            }
        }
    }
}

function Assert-SchemaRefsValid {
    param(
        [object]$Schema,
        [string]$SchemaLabel
    )
    if ($null -eq $Schema) {
        Add-Fail "${SchemaLabel}: cannot validate `$ref pointers because schema is null"
        return
    }
    $defsObj = Get-SafePropertyValue -Obj $Schema -PropertyName '$defs'
    if ($null -eq $defsObj) {
        Add-Fail "${SchemaLabel}: missing '`$defs' object for `$ref resolution"
        return
    }
    $defNames = @($defsObj.PSObject.Properties | ForEach-Object { $_.Name })
    $refs = New-Object 'System.Collections.Generic.List[object]'
    Collect-JsonSchemaRefs -Node $Schema -CurrentPath '$' -Results $refs
    if ($refs.Count -eq 0) {
        Add-Fail "${SchemaLabel}: expected at least one '`$ref' pointer, found 0"
        return
    }
    $danglingCount = 0
    foreach ($entry in $refs) {
        $refStr = [string]$entry.Ref
        if ($refStr -match '^#/\$defs/([^/]+)$') {
            $defName = $Matches[1]
            if (-not ($defNames -contains $defName)) {
                $danglingCount++
                Add-Fail "${SchemaLabel}: dangling `$ref '$refStr' at $($entry.Path) (not found in `$defs)"
            }
        } elseif ($refStr.StartsWith('#/$defs/', [System.StringComparison]::Ordinal)) {
            $danglingCount++
            Add-Fail "${SchemaLabel}: unsupported or dangling `$ref '$refStr' at $($entry.Path)"
        } else {
            $danglingCount++
            Add-Fail "${SchemaLabel}: non-local or malformed `$ref '$refStr' at $($entry.Path)"
        }
    }
    if ($danglingCount -eq 0) {
        Add-Pass "${SchemaLabel}: all $($refs.Count) `$ref pointers resolve in `$defs"
    }
}

function Parse-JsonFile {
    param([string]$RelativePath)
    $fullPath = Assert-NonEmptyFile -RelativePath $RelativePath
    if ($null -eq $fullPath) {
        return $null
    }
    try {
        $raw = Get-Content -LiteralPath $fullPath -Raw -Encoding UTF8
        $parsed = $raw | ConvertFrom-Json
        Add-Pass "Parsed valid JSON: $RelativePath"
        return $parsed
    } catch {
        Add-Fail "Invalid JSON in ${RelativePath}: $($_.Exception.Message)"
        return $null
    }
}

function Test-OutsideStudioWorkspaceClean {
    $workspaceRoot = Split-Path -Path $StudioRoot -Parent
    if (-not (Test-Path -LiteralPath $workspaceRoot -PathType Container)) {
        return
    }

    $wsOutputDir = Join-Path $workspaceRoot "output"
    $wsToolLibDir = Join-Path $workspaceRoot "resources\tool_library"
    $wsWheelLibDir = Join-Path $workspaceRoot "resources\wheel_library"

    foreach ($guardedDir in @($wsOutputDir, $wsToolLibDir, $wsWheelLibDir)) {
        if (Test-Path -LiteralPath $guardedDir -PathType Container) {
            $leaked = @(
                Get-ChildItem -LiteralPath $guardedDir -File -Force |
                Where-Object {
                    $_.Name -like "*.cert.json" -or
                    $_.Name -like "*.cert.md" -or
                    $_.Name -like "*_ground.stl" -or
                    $_.Name -like "*.smc606.json" -or
                    $_.Name -like "*.pvt.json" -or
                    $_.Name -like "*.bas" -or
                    $_.Name -like "*.hmi_recipe.json" -or
                    $_.Name -like "*.bench_sil.json" -or
                    $_.Name -like "*.bench_sil.md"
                }
            )
            if ($leaked.Count -gt 0) {
                Add-Fail "Certification artifact leaked outside machine_sim_studio/ in ${guardedDir}: $($leaked[0].Name)"
            } else {
                Add-Pass "Read-only boundary clean (zero leaked artifacts): $guardedDir"
            }
        }
    }

    $wsBenchStatusFile = Join-Path $workspaceRoot "docs\evidence\smc604-606-bench-status.json"
    if (Test-Path -LiteralPath $wsBenchStatusFile -PathType Leaf) {
        try {
            $benchObj = (Get-Content -LiteralPath $wsBenchStatusFile -Raw -Encoding UTF8) | ConvertFrom-Json
            $hwConn = [bool](Get-SafePropertyValue -Obj $benchObj -PropertyName "hardware_connected")
            $benchCases = @(Get-SafePropertyValue -Obj $benchObj -PropertyName "cases")
            $nonNotRun = @($benchCases | Where-Object { ([string]$_.status) -ne "NOT_RUN" })
            if ((-not $hwConn) -and ($benchCases.Count -eq 9) -and ($nonNotRun.Count -eq 0)) {
                Add-Pass "Physical bench ledger untouched (hardware_connected=false, 9/9 NOT_RUN): docs\evidence\smc604-606-bench-status.json"
            } else {
                Add-Fail "Physical bench ledger tampered in docs\evidence\smc604-606-bench-status.json"
            }
        } catch {
            Add-Fail "Failed to parse docs\evidence\smc604-606-bench-status.json: $($_.Exception.Message)"
        }
    }

    if ($CheckGitCleanOutsideStudio -and (Test-Path -LiteralPath $wsOutputDir -PathType Container) -and (Test-Path -LiteralPath $wsToolLibDir -PathType Container)) {
        $studioFolderName = Split-Path -Path $StudioRoot -Leaf
        $outsideCount = 0
        $topEntries = @(Get-ChildItem -LiteralPath $workspaceRoot)
        foreach ($entry in $topEntries) {
            if ($entry.Name -eq $studioFolderName) {
                continue
            }
            if ($entry.PSIsContainer) {
                $subFiles = @(Get-ChildItem -LiteralPath $entry.FullName -Recurse -File)
                $outsideCount += $subFiles.Count
            } else {
                $outsideCount += 1
            }
        }
        if ($outsideCount -eq 2483) {
            Add-Pass "Outside-studio baseline file count intact: $outsideCount files"
        } else {
            Add-Fail "Outside-studio file count changed: expected 2483, observed $outsideCount"
        }
    }
}

function Test-GitBoundaryClean {
    if (-not $CheckGitCleanOutsideStudio) {
        return
    }
    Test-OutsideStudioWorkspaceClean
    $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
    if ($null -eq $gitCmd) {
        Write-Host "[WARN] -CheckGitCleanOutsideStudio requested, but 'git' is not installed on host; skipping git status." -ForegroundColor Yellow
        return
    }
    $workspaceRoot = Split-Path -Path $StudioRoot -Parent
    $gitDir = Join-Path $workspaceRoot ".git"
    if (-not (Test-Path -LiteralPath $gitDir)) {
        Add-Pass "No outer .git repository in workspace root (isolated inside machine_sim_studio/.git)"
        return
    }
    $statusLines = & git -C $workspaceRoot status --porcelain
    foreach ($line in $statusLines) {
        if ([string]::IsNullOrWhiteSpace($line)) { continue }
        $rel = $line.Substring(3).Trim()
        if (-not ($rel -like "machine_sim_studio*")) {
            Add-Fail "Git modification detected outside machine_sim_studio/: $line"
        }
    }
    Add-Pass "Git boundary check completed"
}

function Test-GateM0 {
    Write-Host "`n=== Gate Check: M0 (Governance, Frozen Contracts v1.1, Verify Harness) ===" -ForegroundColor Cyan

    if (-not (Test-Path -LiteralPath $StudioRoot -PathType Container)) {
        Add-Fail "StudioRoot does not exist: $StudioRoot"
        return
    }

    # 1. Governance Docs
    Assert-FileContainsTokens -RelativePath "docs\00-AGENT-PROTOCOL.md" -Tokens @(
        "Carbon", "Neon", "TDD", "contracts", "verify_gate.ps1"
    )
    Assert-FileContainsTokens -RelativePath "docs\01-ROADMAP-AND-MILESTONES.md" -Tokens @(
        "M0", "M1", "M2", "M3", "M4", "M5", "M6", "Exit Gate",
        "mr_ae20_4axis_grinder", "custom_5axis_xyzbc_grinder",
        "GrindingSubtractivePlugin", "SMC606-IEC", "E01..E26", "laser_tube", "welder_3p2r", "painter_3p2r"
    )
    Assert-FileContainsTokens -RelativePath "docs\02-STATUS.md" -Tokens @(
        "uv", "Node.js", "Git", "2,483"
    )
    Assert-FileContainsTokens -RelativePath "docs\03-DECISIONS.md" -Tokens @(
        "ADR-001", "manifold3d", "world_up", "dual_gantry_coupled", "drivetrain_ratio", "linear_stretch", "PowerShell 5.1"
    )

    # 2. Contracts Index & Normative Markdown Specs
    Assert-FileContainsTokens -RelativePath "docs\contracts\README.md" -Tokens @(
        "1.1", "FROZEN"
    )
    Assert-FileContainsTokens -RelativePath "docs\contracts\kinematics-and-frames.v1.1.md" -Tokens @(
        "+Z", "+Y", "dual_gantry_coupled", "Y1", "Y2", "tilt_sign = -1", "drivetrain_ratio", "linear_stretch"
    )
    Assert-FileContainsTokens -RelativePath "docs\contracts\collision-and-safety.v1.1.md" -Tokens @(
        "CRITICAL", "ADVISORY", "PROCESS", "GUARD_TRIP", "SOLID", "XRAY_GHOST", "HIDDEN", "0.18", "< 0.1 um"
    )
    Assert-FileContainsTokens -RelativePath "docs\contracts\wire-protocol.v1.1.md" -Tokens @(
        "/api/machines", "/ws/sim", "/ws/telemetry", "TelemetryFrame", "SimStateFrame", "Float32Array", "Uint32Array"
    )
    Assert-FileContainsTokens -RelativePath "docs\contracts\embed-mode.v1.1.md" -Tokens @(
        "?embed=true", "ISO_FRONT_RIGHT", "FRONT_OPERATOR", "SIDE_THROAT_CUTAWAY", "REAR_BACKGAUGE", "TOP_DRIVETRAIN", "postMessage"
    )

    # 3. machine-manifest.v1.1.schema.json structural validation
    $manifestSchema = Parse-JsonFile -RelativePath "docs\contracts\machine-manifest.v1.1.schema.json"
    if ($null -ne $manifestSchema) {
        # BS-2: Recursive $ref -> $defs resolution
        Assert-SchemaRefsValid -Schema $manifestSchema -SchemaLabel "manifest"

        # BS-4: UnitsSpec length=mm, angle=deg
        $unitsRequired = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'UnitsSpec', 'required')
        Assert-JsonContainsValues -Collection $unitsRequired -ExpectedValues @("length", "angle") -ContextLabel "manifest.UnitsSpec.required"
        $unitsLengthEnum = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'UnitsSpec', 'properties', 'length', 'enum')
        Assert-JsonContainsValues -Collection $unitsLengthEnum -ExpectedValues @("mm") -ContextLabel "manifest.UnitsSpec.properties.length.enum"
        $unitsAngleEnum = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'UnitsSpec', 'properties', 'angle', 'enum')
        Assert-JsonContainsValues -Collection $unitsAngleEnum -ExpectedValues @("deg") -ContextLabel "manifest.UnitsSpec.properties.angle.enum"

        $manifestWorldUpEnum = Get-SafeNestedProperty -Obj $manifestSchema -Path @('properties', 'world_up', 'enum')
        Assert-JsonContainsValues -Collection $manifestWorldUpEnum -ExpectedValues @("+Z", "+Y") -ContextLabel "manifest.world_up.enum"
        $jointTypeEnum = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'JointSpec', 'properties', 'type', 'enum')
        Assert-JsonContainsValues -Collection $jointTypeEnum -ExpectedValues @("fixed", "prismatic", "revolute", "dual_gantry_coupled", "linear_stretch") -ContextLabel "manifest.JointSpec.type.enum"

        $dualGantryProps = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'DualGantryCoupledSpec', 'properties')
        Assert-ObjectHasProperties -Obj $dualGantryProps -PropertyNames @("primary_axis", "secondary_axis", "span_mm", "tilt_sign", "skew_warning_mm", "skew_trip_mm", "max_tilt_mm") -ContextLabel "manifest.DualGantryCoupledSpec"
        # BS-1: DualGantryCoupledSpec.properties.tilt_sign.default == -1 (safe PSObject.Properties access)
        $tiltSignSpec = Get-SafePropertyValue -Obj $dualGantryProps -PropertyName "tilt_sign"
        if ($null -ne $tiltSignSpec) {
            Assert-ObjectHasProperties -Obj $tiltSignSpec -PropertyNames @("default") -ContextLabel "manifest.DualGantryCoupledSpec.tilt_sign"
            $tiltDefault = Get-SafePropertyValue -Obj $tiltSignSpec -PropertyName "default"
            if ($null -ne $tiltDefault) {
                try {
                    if ([double]$tiltDefault -eq -1) {
                        Add-Pass "manifest.DualGantryCoupledSpec.tilt_sign.default == -1"
                    } else {
                        Add-Fail "manifest.DualGantryCoupledSpec.tilt_sign.default must be -1 (got '$tiltDefault')"
                    }
                } catch {
                    Add-Fail "manifest.DualGantryCoupledSpec.tilt_sign.default is not numeric: '$tiltDefault'"
                }
            }
        }

        $drivetrainProps = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'DrivetrainRatioSpec', 'properties')
        Assert-ObjectHasProperties -Obj $drivetrainProps -PropertyNames @("master_axis", "gearbox_num", "gearbox_denom", "pulley_teeth_motor", "pulley_teeth_screw", "screw_lead_mm", "stage") -ContextLabel "manifest.DrivetrainRatioSpec"
        $linearStretchProps = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'LinearStretchSpec', 'properties')
        Assert-ObjectHasProperties -Obj $linearStretchProps -PropertyNames @("anchor_parent_link", "anchor_target_link", "stretch_axis", "rest_length_mm") -ContextLabel "manifest.LinearStretchSpec"
        $manifestShellEnum = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'ShellVisibilityMode', 'enum')
        Assert-JsonContainsValues -Collection $manifestShellEnum -ExpectedValues @("SOLID", "XRAY_GHOST", "HIDDEN") -ContextLabel "manifest.ShellVisibilityMode.enum"
        $manifestCollisionEnum = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'CollisionLevel', 'enum')
        Assert-JsonContainsValues -Collection $manifestCollisionEnum -ExpectedValues @("CRITICAL", "ADVISORY", "PROCESS", "GUARD_TRIP") -ContextLabel "manifest.CollisionLevel.enum"

        # Auditor Strict-Mode Note: guard LinkSpec.properties.xray_alpha.default via PSObject.Properties checks
        $linkSpecProps = Get-SafeNestedProperty -Obj $manifestSchema -Path @('$defs', 'LinkSpec', 'properties')
        Assert-ObjectHasProperties -Obj $linkSpecProps -PropertyNames @("xray_alpha") -ContextLabel "manifest.LinkSpec.properties"
        $xrayAlphaSpec = Get-SafePropertyValue -Obj $linkSpecProps -PropertyName "xray_alpha"
        if ($null -ne $xrayAlphaSpec) {
            Assert-ObjectHasProperties -Obj $xrayAlphaSpec -PropertyNames @("default") -ContextLabel "manifest.LinkSpec.xray_alpha"
            $xrayDefault = Get-SafePropertyValue -Obj $xrayAlphaSpec -PropertyName "default"
            if ($null -ne $xrayDefault) {
                try {
                    if ([double]$xrayDefault -eq 0.18) {
                        Add-Pass "manifest.LinkSpec.xray_alpha.default == 0.18"
                    } else {
                        Add-Fail "manifest.LinkSpec.xray_alpha.default must be 0.18 (got '$xrayDefault')"
                    }
                } catch {
                    Add-Fail "manifest.LinkSpec.xray_alpha.default is not numeric: '$xrayDefault'"
                }
            }
        }
    }

    # 4. wire-protocol.v1.1.schema.json structural validation
    $wireSchema = Parse-JsonFile -RelativePath "docs\contracts\wire-protocol.v1.1.schema.json"
    if ($null -ne $wireSchema) {
        # BS-2: Recursive $ref -> $defs resolution
        Assert-SchemaRefsValid -Schema $wireSchema -SchemaLabel "wire"

        $wireCollisionEnum = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'CollisionLevel', 'enum')
        Assert-JsonContainsValues -Collection $wireCollisionEnum -ExpectedValues @("CRITICAL", "ADVISORY", "PROCESS", "GUARD_TRIP") -ContextLabel "wire.CollisionLevel.enum"
        $wireShellEnum = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'ShellVisibilityMode', 'enum')
        Assert-JsonContainsValues -Collection $wireShellEnum -ExpectedValues @("SOLID", "XRAY_GHOST", "HIDDEN") -ContextLabel "wire.ShellVisibilityMode.enum"
        $wireCameraEnum = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'CameraPreset', 'enum')
        Assert-JsonContainsValues -Collection $wireCameraEnum -ExpectedValues @("ISO_FRONT_RIGHT", "FRONT_OPERATOR", "SIDE_THROAT_CUTAWAY", "REAR_BACKGAUGE", "TOP_DRIVETRAIN") -ContextLabel "wire.CameraPreset.enum"
        $wireCycleEnum = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'CyclePhase', 'enum')
        Assert-JsonContainsValues -Collection $wireCycleEnum -ExpectedValues @("Idle", "Preparing", "Positioning", "FastApproach", "MuteTransition", "Bending", "Dwell", "Decompression", "Returning", "Completed", "StopRequested", "Stopped", "FaultStopped", "Homing") -ContextLabel "wire.CyclePhase.enum"
        $wirePedalEnum = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'PedalState', 'enum')
        Assert-JsonContainsValues -Collection $wirePedalEnum -ExpectedValues @("Released", "ReadyMid", "DownBend", "EmergencyStop") -ContextLabel "wire.PedalState.enum"

        # BS-5: TelemetryFrame.required AND TelemetryFrame.properties parity
        $telemetryRequired = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'TelemetryFrame', 'required')
        $telemetryProps = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'TelemetryFrame', 'properties')
        $expectedTelemetryFields = @("bootCounter", "sequence", "sourceMonoMs", "clockQuality", "cyclePhase", "stoppedEvidence", "pedal", "safetyStoLatched", "y1Y2SkewMm", "activeFaultCodes", "axes")
        Assert-JsonContainsValues -Collection $telemetryRequired -ExpectedValues $expectedTelemetryFields -ContextLabel "wire.TelemetryFrame.required"
        if ($null -ne $telemetryRequired) {
            $telemetryReqStrings = @($telemetryRequired | ForEach-Object { [string]$_ })
            Assert-ObjectHasProperties -Obj $telemetryProps -PropertyNames $telemetryReqStrings -ContextLabel "wire.TelemetryFrame.properties"
        } else {
            Assert-ObjectHasProperties -Obj $telemetryProps -PropertyNames $expectedTelemetryFields -ContextLabel "wire.TelemetryFrame.properties"
        }

        # BS-3 & BS-5: SimStateFrame required, properties, and world_up enum
        $simRequired = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'SimStateFrame', 'required')
        $simProps = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'SimStateFrame', 'properties')
        $expectedSimFields = @("schema_version", "type", "machine_id", "world_up", "label", "axes", "spindle_on", "has_fatal_crash", "events", "clearances", "probe_latch", "total_frames", "frame_index", "link_matrices")
        Assert-JsonContainsValues -Collection $simRequired -ExpectedValues $expectedSimFields -ContextLabel "wire.SimStateFrame.required"
        if ($null -ne $simRequired) {
            $simReqStrings = @($simRequired | ForEach-Object { [string]$_ })
            Assert-ObjectHasProperties -Obj $simProps -PropertyNames $simReqStrings -ContextLabel "wire.SimStateFrame.properties"
        }
        $simWorldUpEnum = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'SimStateFrame', 'properties', 'world_up', 'enum')
        Assert-JsonContainsValues -Collection $simWorldUpEnum -ExpectedValues @("+Z", "+Y") -ContextLabel "wire.SimStateFrame.properties.world_up.enum"

        $wireDefs = Get-SafePropertyValue -Obj $wireSchema -PropertyName '$defs'
        Assert-ObjectHasProperties -Obj $wireDefs -PropertyNames @("MachineDriveConfigDto", "MachineCalibrationLimitsDto", "PartProgramDto", "PunchDto", "DieDto", "EmbedPostMessage") -ContextLabel "wire.`$defs"

        # BS-5: Key DTO properties aligned with wire-protocol.v1.1.schema.json
        $driveConfigProps = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'MachineDriveConfigDto', 'properties')
        Assert-ObjectHasProperties -Obj $driveConfigProps -PropertyNames @("schemaId", "revision", "ramTopology", "bendingLengthMm", "screwCenterDistanceMm", "scaleCenterDistanceMm", "maxDaylightMm", "maxStrokeMm", "yFeedbackMode", "aopdLaserGuardInstalled", "axes") -ContextLabel "wire.MachineDriveConfigDto.properties"
        $yFeedbackEnum = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'MachineDriveConfigDto', 'properties', 'yFeedbackMode', 'enum')
        Assert-JsonContainsValues -Collection $yFeedbackEnum -ExpectedValues @("WithLinearScale", "WithoutLinearScaleServoOaOb") -ContextLabel "wire.MachineDriveConfigDto.yFeedbackMode.enum"

        $calibLimitsProps = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'MachineCalibrationLimitsDto', 'properties')
        Assert-ObjectHasProperties -Obj $calibLimitsProps -PropertyNames @("schemaId", "revision", "noScaleComplianceMmPerTon", "maxCompensationCapMm", "maxMotorToScaleSlipMm", "fastApproachSpeedMmS", "defaultMuteOffsetMm", "maxWorkingSpeedMmS", "decompressionDistanceMm", "decompressionSpeedMmS", "fastReturnSpeedMmS", "ramAccMmS2", "ramDecMmS2", "eStopDecMmS2", "sCurveJerkMs", "maxMachineTonnageTon", "maxAllowedTiltMm", "dynamicSkewWarningMm", "criticalSkewTripMm") -ContextLabel "wire.MachineCalibrationLimitsDto.properties"

        $partProgramProps = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'PartProgramDto', 'properties')
        Assert-ObjectHasProperties -Obj $partProgramProps -PropertyNames @("partId", "name", "materialId", "thicknessMm", "punchId", "dieId", "bends") -ContextLabel "wire.PartProgramDto.properties"

        $punchProps = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'PunchDto', 'properties')
        Assert-ObjectHasProperties -Obj $punchProps -PropertyNames @("punchId", "heightMm", "radiusMm", "angleDeg", "maxLoadTonPerMeter") -ContextLabel "wire.PunchDto.properties"

        $dieProps = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'DieDto', 'properties')
        Assert-ObjectHasProperties -Obj $dieProps -PropertyNames @("dieId", "vOpeningMm", "heightMm", "radiusMm", "angleDeg", "maxLoadTonPerMeter") -ContextLabel "wire.DieDto.properties"

        $embedProps = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'EmbedPostMessage', 'properties')
        Assert-ObjectHasProperties -Obj $embedProps -PropertyNames @("channel", "type", "payload") -ContextLabel "wire.EmbedPostMessage.properties"
        $embedTypeEnum = Get-SafeNestedProperty -Obj $wireSchema -Path @('$defs', 'EmbedPostMessage', 'properties', 'type', 'enum')
        Assert-JsonContainsValues -Collection $embedTypeEnum -ExpectedValues @("sim:set_camera", "sim:set_visibility", "sim:select_machine", "sim:push_telemetry", "sim:ready", "sim:collision_alert", "sim:error") -ContextLabel "wire.EmbedPostMessage.type.enum"
    }

    Test-GitBoundaryClean
}

$script:PytestCache = @{}
$script:FrontendBuildResult = $null

function Invoke-BackendPytest {
    param([string]$TestSelector, [string]$Label)
    if ($script:PytestCache.ContainsKey($TestSelector)) {
        if ([bool]$script:PytestCache[$TestSelector]) {
            Add-Pass "pytest passed ($Label) [cached from current All-Gate run]"
        } else {
            Add-Fail "pytest failed ($Label) [cached from current All-Gate run]"
        }
        return
    }
    $backendDir = Join-Path $StudioRoot "backend"
    $uvCmd = Get-Command "uv" -ErrorAction SilentlyContinue
    $venvPytest = Join-Path $backendDir ".venv\Scripts\pytest.exe"
    if (Test-Path -LiteralPath $venvPytest) {
        Push-Location $backendDir
        try {
            & $venvPytest $TestSelector -q
            if ($LASTEXITCODE -eq 0) {
                $script:PytestCache[$TestSelector] = $true
                Add-Pass "pytest passed ($Label)"
            } else {
                $script:PytestCache[$TestSelector] = $false
                Add-Fail "pytest failed ($Label, exit=$LASTEXITCODE)"
            }
        } finally { Pop-Location }
    } elseif ($null -ne $uvCmd) {
        Push-Location $backendDir
        try {
            & uv run pytest $TestSelector -q
            if ($LASTEXITCODE -eq 0) {
                $script:PytestCache[$TestSelector] = $true
                Add-Pass "uv run pytest passed ($Label)"
            } else {
                $script:PytestCache[$TestSelector] = $false
                Add-Fail "uv run pytest failed ($Label, exit=$LASTEXITCODE)"
            }
        } finally { Pop-Location }
    } else {
        $script:PytestCache[$TestSelector] = $false
        Add-Fail "Cannot run backend tests ($Label): neither backend\.venv\Scripts\pytest.exe nor 'uv' is available."
    }
}

function Invoke-FrontendBuild {
    if ($null -ne $script:FrontendBuildResult) {
        if ([bool]$script:FrontendBuildResult) {
            Add-Pass "Frontend tests & build passed (npm test + npm run build) [cached from current All-Gate run]"
        } else {
            Add-Fail "Frontend tests or build failed [cached from current All-Gate run]"
        }
        return
    }
    $frontendDir = Join-Path $StudioRoot "frontend"
    $npmCmd = Get-Command "npm" -ErrorAction SilentlyContinue
    if ($null -eq $npmCmd) {
        $script:FrontendBuildResult = $false
        Add-Fail "Cannot build frontend: 'npm' is not installed."
        return
    }
    Push-Location $frontendDir
    try {
        & npm test
        if ($LASTEXITCODE -ne 0) {
            $script:FrontendBuildResult = $false
            Add-Fail "Frontend unit tests failed (npm test exit=$LASTEXITCODE)"
            return
        }
        Add-Pass "Frontend unit tests passed (npm test)"

        & npm run build
        if ($LASTEXITCODE -eq 0) {
            $script:FrontendBuildResult = $true
            Add-Pass "Frontend build passed (npm run build)"
        } else {
            $script:FrontendBuildResult = $false
            Add-Fail "Frontend build failed (exit=$LASTEXITCODE)"
        }
    } finally { Pop-Location }
}

function Test-GateM1 {
    Write-Host "`n=== Gate Check: M1 (Headless Core Engine v1.1) ===" -ForegroundColor Cyan
    $required = @(
        "backend\pyproject.toml",
        "backend\src\machine_sim\core\manifest_schema.py",
        "backend\src\machine_sim\core\geometry_builder.py",
        "backend\src\machine_sim\core\kinematic_tree.py",
        "backend\src\machine_sim\core\collision_engine.py",
        "backend\src\machine_sim\core\virtual_sensors.py"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M1 Core TDD"
    }
}

function Test-GateM2 {
    Write-Host "`n=== Gate Check: M2 (FastAPI + 60Hz WS + React/Three.js + 2 Grinders) ===" -ForegroundColor Cyan
    $required = @(
        "backend\src\machine_sim\drivers\trajectory_player.py",
        "backend\src\machine_sim\server\app.py",
        "machines\mr_ae20_4axis_grinder\machine.json",
        "machines\mr_ae20_4axis_grinder\sample_cycle.json",
        "machines\custom_5axis_xyzbc_grinder\machine.json",
        "frontend\package.json"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M2 Server & Grinders"
        Invoke-FrontendBuild
    }
}

function Test-GateM3 {
    Write-Host "`n=== Gate Check: M3 (GrindingSubtractivePlugin + 2D Edge Metrology) ===" -ForegroundColor Cyan
    $required = @(
        "backend\src\machine_sim\plugins\base_plugin.py",
        "backend\src\machine_sim\plugins\grinding_subtractive.py"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M3 Boolean & Metrology"
        Invoke-FrontendBuild
    }
}

function Test-GateM4 {
    Write-Host "`n=== Gate Check: M4 (Visual Machine Builder / URDF + Live SMC606-IEC Bridge) ===" -ForegroundColor Cyan
    $required = @(
        "backend\src\machine_sim\core\urdf_io.py",
        "backend\src\machine_sim\drivers\manual_jog.py",
        "backend\src\machine_sim\drivers\headless_batch.py",
        "backend\src\machine_sim\drivers\smc606_bridge.py"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M4 URDF & SMC606 Bridge"
        Invoke-FrontendBuild
    }
}

function Test-GateM5 {
    Write-Host "`n=== Gate Check: M5 (7-Axis Electric Servo Pressbrake E01..E26 & TelemetryFrame) ===" -ForegroundColor Cyan
    $required = @(
        "machines\electric_servo_pressbrake_7axis\machine.json",
        "backend\src\machine_sim\plugins\pressbrake_bending.py",
        "backend\src\machine_sim\drivers\pressbrake_telemetry.py"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M5 Pressbrake E01..E26"
        Invoke-FrontendBuild
    }
}

function Test-GateM6 {
    Write-Host "`n=== Gate Check: M6 (Multi-Machine Expansion: Laser Tube & 3P2R Robots) ===" -ForegroundColor Cyan
    $required = @(
        "machines\laser_tube\machine.json",
        "machines\welder_3p2r\machine.json",
        "machines\painter_3p2r\machine.json",
        "backend\src\machine_sim\plugins\laser_tube.py",
        "backend\src\machine_sim\plugins\arc_welding_3p2r.py",
        "backend\src\machine_sim\plugins\spray_painting_3p2r.py"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M6 Multi-Machine"
        Invoke-FrontendBuild
    }
}

function Test-GateM7 {
    Write-Host "`n=== Gate Check: M7 (CAM-Grade CAD Machine Builder STL/STEP/GLB & .msim Archive) ===" -ForegroundColor Cyan
    $required = @(
        "backend\src\machine_sim\builder\__init__.py",
        "backend\src\machine_sim\builder\cad_importer.py",
        "backend\src\machine_sim\builder\assembly_ops.py",
        "backend\src\machine_sim\builder\package_archive.py",
        "frontend\src\utils\cadBuilderHelpers.ts",
        "frontend\src\components\BuilderViewportAids3D.tsx"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M7 CAD Machine Builder & .msim Archive"
        Invoke-FrontendBuild
    }
}

function Test-GateM8 {
    Write-Host "`n=== Gate Check: M8 (Multi-Dialect G-Code / ISO -> MachineSteps & Decoupled ToolSet/Tooling) ===" -ForegroundColor Cyan
    $required = @(
        "backend\src\machine_sim\gcode\__init__.py",
        "backend\src\machine_sim\gcode\machine_steps.py",
        "backend\src\machine_sim\gcode\iso_compiler.py",
        "backend\src\machine_sim\tooling\__init__.py",
        "backend\src\machine_sim\tooling\tool_library.py",
        "frontend\src\utils\gcodeHelpers.ts",
        "frontend\src\components\GcodeDebuggerPanel.tsx",
        "frontend\src\components\ToolingManagerPanel.tsx"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M8 G-Code Compiler & Tooling Library"
        Invoke-FrontendBuild
    }
}

function Test-GateM9 {
    Write-Host "`n=== Gate Check: M9 (Live PLC/CNC Variable Mapper ConfigEditor & 1-Click Production Launcher) ===" -ForegroundColor Cyan
    $required = @(
        "backend\src\machine_sim\drivers\plc_config_mapper.py",
        "frontend\src\utils\plcConfigHelpers.ts",
        "frontend\src\components\PlcConfigEditorPanel.tsx",
        "scripts\start_studio.ps1"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }
    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M9 PLC ConfigEditor & Single-Port SPA"
        Invoke-FrontendBuild
    }
}

function Test-GateM10 {
    Write-Host "`n=== Gate Check: M10 (Git Baseline v1.1.0-hardened & Closed-Loop Grinder CAM Certification Gate) ===" -ForegroundColor Cyan
    $required = @(
        ".gitignore",
        "docs\plans\M10-GIT-BASELINE-AND-CAM-CERTIFICATION-PLAN.md",
        "backend\src\machine_sim\certification\__init__.py",
        "backend\src\machine_sim\certification\workspace_catalog.py",
        "backend\src\machine_sim\certification\grinder_cert_gate.py",
        "backend\src\machine_sim\certification\cli.py",
        "backend\tests\test_m10_cam_certification_gate.py",
        "scripts\certify_cam.ps1",
        "frontend\src\utils\certificationHelpers.ts",
        "frontend\tests\m10CertificationUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        Add-Pass "Internal Git repository present: .git"
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                Add-Pass "Git baseline tag 'v1.1.0-hardened' verified ($shortHash)"
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        } else {
            Add-Fail "Cannot verify v1.1.0-hardened tag: 'git' executable not found"
        }
    } else {
        Add-Fail "Missing internal Git repository directory: $studioGitDir"
    }

    if ($Milestone -eq "M10" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M10 Closed-Loop Grinder CAM Certification Gate"
        Invoke-FrontendBuild
    }
}

function Test-GateM11 {
    Write-Host "`n=== Gate Check: M11 (Parametric End-Face Grinder CAM Synthesizer & SMC604/606 Closed-Loop SIL) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M11-PARAMETRIC-ENDFACE-CAM-AND-SMC606-SIL-PLAN.md",
        "backend\src\machine_sim\cam\__init__.py",
        "backend\src\machine_sim\cam\endface_synthesizer.py",
        "backend\src\machine_sim\cam\smc606_sil_runner.py",
        "backend\tests\test_m11_endface_cam_and_smc606_sil.py",
        "frontend\tests\m11CamSynthesizerUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts and core/*.py 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts or core/*.py modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M11" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M11 Parametric End-Face CAM & SMC606 SIL"
        Invoke-FrontendBuild
    }
}

function Test-GateM12 {
    Write-Host "`n=== Gate Check: M12 (SMC600 Stand-Alone BASIC ReviewOnly=1 Post, HMI Handshake & F01..C01 Bench SIL) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M12-SMC600-BASIC-POST-AND-BENCH-SIL-PLAN.md",
        "backend\src\machine_sim\cam\smc600_basic_post.py",
        "backend\src\machine_sim\cam\smc600_bench_sil.py",
        "backend\tests\test_m12_smc600_basic_and_bench_sil.py",
        "frontend\tests\m12Smc600ExportUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts and core/*.py 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts or core/*.py modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M12" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M12 SMC600 BASIC Post & F01..C01 Bench SIL"
        Invoke-FrontendBuild
    }
}

function Test-GateM13 {
    Write-Host "`n=== Gate Check: M13 (Helical OD & End-Gash CAM XYZ+C, Radial 2D Metrology & SMC600 PVT ReviewOnly=1 Post) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M13-HELICAL-OD-GASH-CAM-AND-PVT-POST-PLAN.md",
        "backend\src\machine_sim\cam\helical_flute_synthesizer.py",
        "backend\src\machine_sim\cam\smc600_pvt_post.py",
        "backend\tests\test_m13_helical_cam_radial_metrology_and_pvt.py",
        "frontend\tests\m13HelicalPvtAndRadialUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts and core/*.py 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts or core/*.py modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M13" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M13 Helical OD/Gash CAM, Radial Metrology & SMC600 PVT Post"
        Invoke-FrontendBuild
    }
}

function Test-GateM14 {
    Write-Host "`n=== Gate Check: M14 (5-Axis Ball-Nose & Corner-Radius CAM XYZ+B+C, Meridional Metrology & SMC606 PVT Bench SIL) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M14-BALLNOSE-CORNER-5AXIS-CAM-AND-PVT-BENCH-SIL-PLAN.md",
        "backend\src\machine_sim\cam\ballnose_5axis_synthesizer.py",
        "backend\src\machine_sim\cam\smc600_pvt_post.py",
        "backend\src\machine_sim\cam\smc600_bench_sil.py",
        "backend\tests\test_m14_ballnose_5axis_cam_metrology_and_pvt_sil.py",
        "frontend\tests\m14Ballnose5AxisAndMeridionalUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts and core/*.py 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts or core/*.py modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M14" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M14 5-Axis Ball-Nose/Corner CAM, Meridional Metrology & SMC606 PVT Bench SIL"
        Invoke-FrontendBuild
    }
}

function Test-GateM15 {
    Write-Host "`n=== Gate Check: M15 (Fluting-from-Solid & Core-Taper CAM, Radial Rake/Gullet Metrology & Multi-Wheel Complete Tool) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M15-FLUTING-FROM-SOLID-RAKE-METROLOGY-AND-MULTIWHEEL-CAM-PLAN.md",
        "backend\src\machine_sim\cam\fluting_from_solid_synthesizer.py",
        "backend\src\machine_sim\cam\smc600_pvt_post.py",
        "backend\src\machine_sim\cam\smc600_bench_sil.py",
        "backend\tests\test_m15_fluting_from_solid_rake_metrology_and_multiwheel_cam.py",
        "frontend\tests\m15FlutingFromSolidAndMultiWheelUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts and core/*.py 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts or core/*.py modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M15" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M15 Fluting-from-Solid CAM, Radial Rake/Gullet Metrology & Multi-Wheel PVT/SIL"
        Invoke-FrontendBuild
    }
}

function Test-GateM16 {
    Write-Host "`n=== Gate Check: M16 (Real MR-AE20 Dual-Wheel Y-Spindle Digital Twin, 2-Station Probing X0+C0, Gash->Sec->Prim CAM & SMC604-BAS) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M16-REAL-MR-AE20-DUALWHEEL-PROBING-AND-ENDFACE-CAM-PLAN.md",
        "machines\mr_ae20_dualwheel_grinder\machine.json",
        "machines\mr_ae20_dualwheel_grinder\sample_cycle.json",
        "backend\src\machine_sim\cam\mr_ae20_probing.py",
        "backend\src\machine_sim\cam\mr_ae20_dualwheel_synthesizer.py",
        "backend\src\machine_sim\cam\smc600_basic_post.py",
        "backend\src\machine_sim\cam\smc600_bench_sil.py",
        "backend\tests\test_m16_real_mr_ae20_dualwheel_probing_and_cam.py",
        "frontend\tests\m16MrAe20DualWheelUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" "machines/mr_ae20_4axis_grinder/machine.json" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts, core/*.py, and mr_ae20_4axis_grinder/machine.json 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts, core/*.py, or mr_ae20_4axis_grinder/machine.json modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M16" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M16 Real MR-AE20 Dual-Wheel Twin, 2-Station Probing, Gash->Sec->Prim CAM & SMC604-BAS SIL"
        Invoke-FrontendBuild
    }
}

function Test-GateM17 {
    Write-Host "`n=== Gate Check: M17 (Complete Single-Setup Real MR-AE20 Helical OD Relief, 4-Axis Corner-Chamfer, All-Flute Integrity & Unified Dual-Latch XYZ+C PVT SMC604-BAS) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M17-REAL-MR-AE20-COMPLETE-REGRIND-HELICAL-OD-AND-PVT-PLAN.md",
        "machines\mr_ae20_dualwheel_grinder\machine.json",
        "backend\src\machine_sim\cam\mr_ae20_probing.py",
        "backend\src\machine_sim\cam\mr_ae20_dualwheel_synthesizer.py",
        "backend\src\machine_sim\cam\smc600_pvt_post.py",
        "backend\src\machine_sim\cam\smc600_bench_sil.py",
        "backend\tests\test_m17_real_mr_ae20_complete_regrind_helical_od_and_pvt.py",
        "frontend\tests\m17MrAe20CompleteRegrindPvtUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" "machines/mr_ae20_4axis_grinder/machine.json" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts, core/*.py, and mr_ae20_4axis_grinder/machine.json 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts, core/*.py, or mr_ae20_4axis_grinder/machine.json modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M17" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M17 Complete Single-Setup Real MR-AE20 Helical OD, Corner-Chamfer, All-Flute Integrity & Unified Dual-Latch XYZ+C PVT"
        Invoke-FrontendBuild
    }
}

function Test-GateM18 {
    Write-Host "`n=== Gate Check: M18 (Configurable Multi-Machine Shop-Floor Operator Touch HMI, Weintek/MCGS Modbus/IEEE Register Map & SMC604/606 Safe Air-Cut / Commissioning Pack) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M18-CONFIGURABLE-OPERATOR-TOUCH-HMI-AND-SMC600-COMMISSIONING-PLAN.md",
        "backend\src\machine_sim\hmi\__init__.py",
        "backend\src\machine_sim\hmi\pin_auth.py",
        "backend\src\machine_sim\hmi\schema.py",
        "backend\src\machine_sim\hmi\default_profiles.py",
        "backend\src\machine_sim\hmi\register_map_exporter.py",
        "backend\src\machine_sim\hmi\air_cut.py",
        "backend\src\machine_sim\hmi\commissioning_pack.py",
        "backend\src\machine_sim\hmi\api_routes.py",
        "backend\tests\test_m18_operator_hmi_aircut_and_commissioning.py",
        "frontend\src\utils\operatorHmiHelpers.ts",
        "frontend\src\components\OperatorDroAndViewport.tsx",
        "frontend\src\components\OperatorConfiguratorTab.tsx",
        "frontend\src\components\OperatorHmiView.tsx",
        "frontend\tests\m18OperatorTouchHmiAndConfiguratorUx.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" "machines/mr_ae20_4axis_grinder/machine.json" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts, core/*.py, and mr_ae20_4axis_grinder/machine.json 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts, core/*.py, or mr_ae20_4axis_grinder/machine.json modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M18" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M18 Configurable Multi-Machine Operator Touch HMI, Weintek/MCGS Register Map & SMC604/606 Air-Cut/Commissioning Pack"
        Invoke-FrontendBuild
    }
}

function Test-GateM19 {
    Write-Host "`n=== Gate Check: M19 (Hardware-Faithful MR-AE20 Motor-Top 2-Station Probe 3D Geometry, 6-Step Real End-Mill Grinding Workflow across 2..6 Flutes & HMI Probe Home/Speed Calibration) ===" -ForegroundColor Cyan
    $required = @(
        "docs\plans\M19-HARDWARE-FAITHFUL-MR-AE20-3D-PROBES-AND-6STEP-WORKFLOW-PLAN.md",
        "machines\mr_ae20_dualwheel_grinder\machine.json",
        "machines\mr_ae20_dualwheel_grinder\sample_cycle.json",
        "backend\src\machine_sim\cam\mr_ae20_probing.py",
        "backend\src\machine_sim\cam\mr_ae20_dualwheel_synthesizer.py",
        "backend\src\machine_sim\cam\smc600_basic_post.py",
        "backend\src\machine_sim\cam\smc600_pvt_post.py",
        "backend\src\machine_sim\cam\smc600_bench_sil.py",
        "backend\src\machine_sim\drivers\headless_batch.py",
        "backend\src\machine_sim\certification\grinder_cert_gate.py",
        "backend\src\machine_sim\hmi\default_profiles.py",
        "backend\tests\test_m19_hardware_faithful_probes_6step_and_hmi.py",
        "frontend\src\utils\viewportHelpers.ts",
        "frontend\src\utils\operatorHmiHelpers.ts",
        "frontend\tests\m19HardwareFaithful3dProbesAnd6StepHmi.test.ts"
    )
    $allPresent = $true
    foreach ($f in $required) {
        if ($null -eq (Assert-NonEmptyFile -RelativePath $f)) { $allPresent = $false }
    }

    $studioGitDir = Join-Path $StudioRoot ".git"
    if (Test-Path -LiteralPath $studioGitDir -PathType Container) {
        $gitCmd = Get-Command "git" -ErrorAction SilentlyContinue
        if ($null -ne $gitCmd) {
            $tagCommit = (& git -C $StudioRoot rev-parse -q --verify "refs/tags/v1.1.0-hardened^{commit}" 2>$null)
            if ($LASTEXITCODE -eq 0 -and (-not [string]::IsNullOrWhiteSpace([string]$tagCommit))) {
                $shortHash = ([string]$tagCommit).Trim().Substring(0, 7)
                if ($shortHash -eq "4534a66") {
                    Add-Pass "Git baseline tag 'v1.1.0-hardened' intact at 4534a66"
                } else {
                    Add-Fail "Git baseline tag 'v1.1.0-hardened' drifted from 4534a66 to $shortHash"
                }
                $frozenDiff = @(& git -C $StudioRoot diff --name-only "v1.1.0-hardened" -- "docs/contracts" "backend/src/machine_sim/core" "machines/mr_ae20_4axis_grinder/machine.json" 2>$null)
                $nonEmptyDiff = @($frozenDiff | Where-Object { -not [string]::IsNullOrWhiteSpace([string]$_) })
                if ($nonEmptyDiff.Count -eq 0) {
                    Add-Pass "Frozen v1.1 contracts, core/*.py, and mr_ae20_4axis_grinder/machine.json 100% unmodified since v1.1.0-hardened"
                } else {
                    Add-Fail "Frozen v1.1 contracts, core/*.py, or mr_ae20_4axis_grinder/machine.json modified: $($nonEmptyDiff[0])"
                }
            } else {
                Add-Fail "Git baseline tag 'v1.1.0-hardened' missing inside machine_sim_studio/.git"
            }
        }
    }

    if ($Milestone -eq "M19" -and $CheckGitCleanOutsideStudio) {
        Test-GitBoundaryClean
    } else {
        Test-OutsideStudioWorkspaceClean
    }

    if ($allPresent) {
        Invoke-BackendPytest -TestSelector "tests" -Label "M19 Hardware-Faithful MR-AE20 Motor-Top 2-Station Probe 3D Geometry, 6-Step Real Workflow across 2..6 Flutes & HMI Probe Calibration"
        Invoke-FrontendBuild
    }
}

switch ($Milestone) {
    "M0" { Test-GateM0 }
    "M1" { Test-GateM1 }
    "M2" { Test-GateM2 }
    "M3" { Test-GateM3 }
    "M4" { Test-GateM4 }
    "M5" { Test-GateM5 }
    "M6" { Test-GateM6 }
    "M7" { Test-GateM7 }
    "M8" { Test-GateM8 }
    "M9" { Test-GateM9 }
    "M10" { Test-GateM10 }
    "M11" { Test-GateM11 }
    "M12" { Test-GateM12 }
    "M13" { Test-GateM13 }
    "M14" { Test-GateM14 }
    "M15" { Test-GateM15 }
    "M16" { Test-GateM16 }
    "M17" { Test-GateM17 }
    "M18" { Test-GateM18 }
    "M19" { Test-GateM19 }
    "All" {
        Test-GateM0
        Test-GateM1
        Test-GateM2
        Test-GateM3
        Test-GateM4
        Test-GateM5
        Test-GateM6
        Test-GateM7
        Test-GateM8
        Test-GateM9
        Test-GateM10
        Test-GateM11
        Test-GateM12
        Test-GateM13
        Test-GateM14
        Test-GateM15
        Test-GateM16
        Test-GateM17
        Test-GateM18
        Test-GateM19
    }
}

Write-Host "`n--- Verification Summary ($Milestone) ---" -ForegroundColor Cyan
Write-Host "StudioRoot : $StudioRoot"
Write-Host "Passed     : $($script:Passes.Count)"
Write-Host "Failed     : $($script:Failures.Count)"

if ($script:Failures.Count -gt 0) {
    Write-Host "GATE RESULT: FAILED" -ForegroundColor Red
    exit 1
}

Write-Host "GATE RESULT: PASSED" -ForegroundColor Green
exit 0
