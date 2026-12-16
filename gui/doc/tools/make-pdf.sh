#!/usr/bin/env bash
# Собирает PDF руководства из gui/doc/README.md: pandoc -> HTML (картинки внутри) -> Chromium -> PDF.
# Ссылки оглавления работают внутри PDF, разделы попадают в закладки.
# Использование: gui/doc/tools/make-pdf.sh [выходной.pdf]
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
doc=$(cd "$here/.." && pwd)
out=${1:-$doc/XR_SERVO_42D_руководство.pdf}
chromium=$(command -v chromium || command -v chromium-browser || command -v google-chrome)

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

# gfm: якоря заголовков как на GitHub, чтобы ссылки оглавления README совпали
# hidpi.lua: снимки 2x выводятся в половину ширины в пикселях (пути картинок — от doc/)
(cd "$doc" && pandoc -f gfm -t html5 --standalone --embed-resources \
  --lua-filter "$here/hidpi.lua" --resource-path="$doc" --css "$here/pdf.css" \
  --metadata pagetitle="XR_SERVO_42D — руководство" --metadata lang=ru \
  "$doc/README.md" -o "$tmp/manual.html")

"$chromium" --headless --disable-gpu --no-first-run --user-data-dir="$tmp/profile" \
  --no-pdf-header-footer --generate-pdf-document-outline \
  --print-to-pdf="$out" "file://$tmp/manual.html" 2>/dev/null

echo "PDF: $out"
