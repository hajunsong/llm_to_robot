# 보고서 HTML 을 Word 로 열어 docx 로 저장한다. 그림을 문서 안에 넣고 표와 줄 간격을 정리한다.
#   pwsh docs/보고_20261218/html_to_docx.ps1 [확인용 PDF 경로]
param($pdf)
$dir = $PSScriptRoot
$word = New-Object -ComObject Word.Application
$word.Visible = $false
try {
  $doc = $word.Documents.Open("$dir\LLM_to_Robot_진행보고서.html", $false, $false)
  $doc.SaveAs2("$dir\LLM_to_Robot_진행보고서.docx", 16)
  $doc.ActiveWindow.View.Type = 3
  $doc.PageSetup.PaperSize = 7
  $doc.PageSetup.TopMargin = 62; $doc.PageSetup.BottomMargin = 62
  $doc.PageSetup.LeftMargin = 62; $doc.PageSetup.RightMargin = 62
  $pf = $doc.Content.ParagraphFormat
  $pf.AddSpaceBetweenFarEastAndAlpha = 0; $pf.AddSpaceBetweenFarEastAndDigit = 0; $pf.KeepWithNext = 0
  foreach ($p in @($doc.Paragraphs)) {
    if ($p.OutlineLevel -le 2) { $p.KeepWithNext = -1 }
    if ($p.Range.Text -match '\[\[IMG:(.+?)\]\]') {
      $file = Join-Path "$dir\assets" ($Matches[1] -replace '/', '\')
      $r = $p.Range; $r.MoveEnd(1, -1) | Out-Null; $r.Text = ""
      $pic = $doc.InlineShapes.AddPicture($file, $false, $true, $r)
      $pic.LockAspectRatio = -1; $pic.Width = 470
      $p.KeepWithNext = -1
    }
  }
  foreach ($t in $doc.Tables) {
    $t.Rows.AllowBreakAcrossPages = 0; $t.Rows.Item(1).HeadingFormat = -1
    $t.Range.ParagraphFormat.SpaceBefore = 0; $t.Range.ParagraphFormat.SpaceAfter = 0
    $t.Range.ParagraphFormat.LineSpacingRule = 0
  }
  $doc.Save()
  "pages=" + $doc.ComputeStatistics(2) + " tables=" + $doc.Tables.Count + " pictures=" + $doc.InlineShapes.Count
  if ($pdf) { $doc.ExportAsFixedFormat($pdf, 17); "pdf: $pdf" }
  $doc.Close($false)
} finally { $word.Quit() }
