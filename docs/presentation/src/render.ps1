param([string]$Pptx, [string]$OutDir)
New-Item -ItemType Directory -Force $OutDir | Out-Null
Get-ChildItem $OutDir -Filter *.png | Remove-Item -Force
$app = New-Object -ComObject PowerPoint.Application
try {
  $pres = $app.Presentations.Open($Pptx, $true, $false, $false)
  $i = 0
  foreach ($s in $pres.Slides) { $i++; $s.Export((Join-Path $OutDir ("s{0:D2}.png" -f $i)), 'PNG', 1600, 900) }
  $pres.Close()
  "rendered $i"
} finally { $app.Quit() }
