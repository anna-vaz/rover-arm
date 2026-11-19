# Compile a C# helper against the SOLIDWORKS interop assemblies and run it.
# Usage (from Git Bash):
#   powershell.exe -NoProfile -ExecutionPolicy Bypass -File cad/sw/run.ps1 CadCheck
# Env var ARM_ASM = assembly path (default D:\Projects\rover-arm\cad\rover_arm.SLDASM).
param([string]$Step = 'CadCheck')
$ErrorActionPreference = 'Stop'
$here  = Split-Path -Parent $MyInvocation.MyCommand.Path
$redist = 'C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\api\redist'
$refs = @("$redist\SolidWorks.Interop.sldworks.dll", "$redist\SolidWorks.Interop.swconst.dll",
          "$redist\SolidWorks.Interop.swmotionstudy.dll", "$redist\SolidWorks.Interop.cosworks.dll", "System.Core")
foreach ($r in $refs) { if ($r -like "*.dll") { [void][System.Reflection.Assembly]::LoadFrom($r) } }
$lines = Get-Content "$here\$Step.cs"
$usings = $lines | Where-Object { $_ -match '^using [\w\.]+;' } | Sort-Object -Unique
$body   = $lines | Where-Object { $_ -notmatch '^using [\w\.]+;' }
Add-Type -TypeDefinition (($usings + $body) -join "`n") -ReferencedAssemblies $refs -Language CSharp
$out = Join-Path (Split-Path -Parent (Split-Path -Parent $here)) 'results'
Invoke-Expression "[$Step]::Run('$out')"
