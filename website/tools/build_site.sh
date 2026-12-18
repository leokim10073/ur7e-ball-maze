#!/usr/bin/env bash
# Assemble the published site: website/v3 at the root, with the shared files it
# loads from website/ (data.js, vendor/, img/) copied beside it.
# Usage: bash website/tools/build_site.sh <output dir>
set -euo pipefail
out="${1:?output directory}"
src="$(cd "$(dirname "$0")/.." && pwd)"
rm -rf "$out"
mkdir -p "$out"
cp -r "$src/v3/." "$out/"
rm -rf "$out/demo"
cp -r "$src/data.js" "$src/vendor" "$src/img" "$out/"
touch "$out/.nojekyll"
# index.html reaches the shared files with ../ ; they now sit beside it
sed -i 's#"\.\./\(data\.js\|vendor/\|img/\)#"\1#g' "$out/index.html"
if grep -q '"\.\./' "$out/index.html"; then
  echo "index.html still points outside the site:" >&2
  grep -o '"\.\./[^"]*"' "$out/index.html" >&2
  exit 1
fi
