#!/bin/sh
# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Checks the docs, Java source text and vendordep files for mistakes that no compiler catches.
# Prints every problem and exits non-zero if there is one. Needs only POSIX tools and git.
#
# Usage: sh scripts/check-docs-and-vendordep.sh

set -eu

root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
cd "$root"

MAX_TUTORIAL_WORDS=1200

work=$(mktemp -d "${TMPDIR:-/tmp}/yapl-docs-check.XXXXXX")
trap 'rm -rf "$work"' EXIT
trap 'exit 1' HUP INT TERM
problems="$work/problems"
: >"$problems"

# Copies "file:line:text" matches from stdin to the problem list under one heading.
report() {
  cat >"$work/matches"
  if [ -s "$work/matches" ]; then
    printf '\n%s\n' "$1" >>"$problems"
    sed 's/^/  /' "$work/matches" >>"$problems"
  fi
}

# grep exits 1 when nothing matches, which is the good case here. Real errors still stop the script.
# /dev/null makes grep print the file name even for a single file.
search() {
  pattern=$1
  list=$2
  while IFS= read -r file; do
    status=0
    LC_ALL=C grep -nE -e "$pattern" -- "$file" /dev/null || status=$?
    [ "$status" -le 1 ] || exit "$status"
  done <"$list"
}

# Prints the first value of a top-level "key": "value" pair in a JSON file.
json_value() {
  sed -n "s/.*\"$2\"[[:space:]]*:[[:space:]]*\"\\([^\"]*\\)\".*/\\1/p" "$1" | head -n 1
}

{
  printf '%s\n' README.md CONTRIBUTING.md AGENTS.md studio/README.md
  find docs -type f -name '*.md' | sort
} >"$work/markdown"
find yapl-*/src -type f -name '*.java' | sort >"$work/java"
find docs -type f -name '*.svg' | sort >"$work/svg"
find docs/documentation/tutorials -type f -name '*.md' | sort >"$work/tutorials"
find docs/documentation/how-to -type f -name '*.md' | sort >"$work/how-to"
cat "$work/markdown" "$work/java" "$work/svg" >"$work/ascii-files"
cat "$work/markdown" "$work/java" >"$work/wording-files"

# An empty list would make every check below pass without looking at anything.
for list in markdown java svg tutorials how-to; do
  if [ "$(wc -l <"$work/$list")" -lt 2 ]; then
    echo "No files found for the $list check. Was the repository layout changed?" >&2
    exit 1
  fi
done

# a) 7-bit ASCII only.
non_ascii=$(printf '[^\001-\177]')
search "$non_ascii" "$work/ascii-files" >"$work/found"
report "Non-ASCII characters (use plain quotes, hyphens and 'deg'):" <"$work/found"

# b) 2027 names: SystemCore and first.robot.
search '[Rr][Oo][Bb][Oo][Rr][Ii][Oo]|(^|[^A-Za-z0-9_])RIO([^A-Za-z0-9_]|$)|Systemcore' \
  "$work/wording-files" >"$work/found"
report "Wrong controller name (write SystemCore):" <"$work/found"
search 'frc\.robot' "$work/wording-files" >"$work/found"
report "Old robot package (write first.robot):" <"$work/found"

# c) Vendordep files agree with yapl.json, build.gradle and vendordepJson.gradle.
expected_wpilib=$(json_value yapl.json wpilibVersion)
expected_version=$(sed -n 's/^ext\.pubVersion.*"\([^"]*\)"[[:space:]]*$/\1/p' build.gradle)
if [ -z "$expected_wpilib" ] || [ -z "$expected_version" ]; then
  echo "Could not read wpilibVersion from yapl.json or pubVersion from build.gradle." >&2
  exit 1
fi
for name in yapl_core yapl_commands2 yapl_commands3; do
  file="vendordeps/$name.json"
  if [ ! -f "$file" ]; then
    echo "$file is missing"
    continue
  fi
  if grep -qE '"(frcYear|wpilibYear)"' "$file"; then
    echo "$file: the WPILib 2027 key is wpilibVersion, not frcYear or wpilibYear"
  fi
  wpilib=$(json_value "$file" wpilibVersion)
  [ "$wpilib" = "$expected_wpilib" ] || echo "$file: wpilibVersion is '$wpilib', not '$expected_wpilib'"
  sed -n 's/.*"version"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p' "$file" | sort -u |
    while IFS= read -r version; do
      [ "$version" = "$expected_version" ] ||
        echo "$file: version is '$version', not '$expected_version'"
    done
  [ "$name" = yapl_core ] && continue
  uuid=$(json_value "$file" uuid)
  grep -qF "'$uuid'" vendordepJson.gradle || echo "$file: uuid '$uuid' is not in vendordepJson.gradle"
  grep -q '"conflictsWith"' "$file" || echo "$file: conflictsWith is missing"
done >"$work/found"
report "Vendordep file out of date (run ./gradlew vendordepJsons and copy build/maven/*.json):" \
  <"$work/found"

# d) Balanced code fences, and no numbered headings inside GitBook steppers.
while IFS= read -r file; do
  awk '
    /^[ \t]*```/ { fences++; last = FNR; next }
    fences % 2 == 1 { next }
    /[{]% *stepper *%[}]/ { stepper = 1 }
    /[{]% *endstepper *%[}]/ { stepper = 0 }
    stepper && /^#+[ \t]+([Ss]tep[ \t]+[0-9]|[0-9]+[.):]([ \t]|$))/ {
      print "heading:" FILENAME ":" FNR ":" $0
    }
    END { if (fences % 2 == 1) print "fence:" FILENAME ":" last ": last code fence" }
  ' "$file"
done <"$work/markdown" >"$work/structure"
sed -n 's/^fence://p' "$work/structure" >"$work/found"
report "Odd number of code fences:" <"$work/found"
sed -n 's/^heading://p' "$work/structure" >"$work/found"
report "Numbered heading inside a stepper (GitBook numbers the steps):" <"$work/found"

# e) Every step in a tutorial tells the reader how to check it, and what to do if it failed.
while IFS= read -r file; do
  awk '
    /[{]% *step *%[}]/ { inside = 1; start = FNR; check = 0; fixes = 0 }
    inside && /^\*\*Check it:\*\*/ { check = 1 }
    inside && check && /^\* \*\*/ { fixes++ }
    /[{]% *endstep *%[}]/ {
      if (!check) print FILENAME ":" start ": step has no **Check it:** line"
      else if (!fixes) print FILENAME ":" start ": step has no \"* **problem:** fix\" after Check it"
      inside = 0
    }
  ' "$file"
done <"$work/tutorials" >"$work/found"
report "Tutorial step without a check or a fix:" <"$work/found"

# f) How-to titles are questions, and the sidebar uses the same title.
while IFS= read -r file; do
  title=$(awk '/^```/ { code = !code } !code && /^# / { sub(/^# /, ""); print; exit }' "$file")
  case $title in
    "How do I "*"?") ;;
    *) echo "$file: '$title' is not a \"How do I ...?\" question" ;;
  esac
  grep -qF "[$title](${file#docs/documentation/})" docs/documentation/SUMMARY.md ||
    echo "$file: SUMMARY.md uses a different title"
done <"$work/how-to" >"$work/found"
report "How-to title:" <"$work/found"

# g) Every page is listed in the SUMMARY.md of its space.
for space in home documentation api-reference changelog; do
  summary="docs/$space/SUMMARY.md"
  if [ ! -f "$summary" ]; then
    echo "$summary is missing"
    continue
  fi
  find "docs/$space" -type f -name '*.md' ! -name SUMMARY.md | sort | while IFS= read -r page; do
    grep -qF "](${page#"docs/$space/"})" "$summary" || echo "$page is not in $summary"
  done
done >"$work/found"
report "Page or summary missing:" <"$work/found"

# h) No personal machine names or sandbox paths. The brackets keep this file from matching itself.
status=0
git grep --untracked -nIE -e 'nmo[e]1' -e 'claude-sandbo[x]' -e '/home/claud[e]' \
  -e '/workspace/repo[s]' -- . >"$work/found" || status=$?
if [ "$status" -gt 1 ]; then
  echo "git grep failed. Run this script inside a git checkout." >&2
  exit 1
fi
report "Personal or sandbox path:" <"$work/found"

# i) Relative links and images lead to a file, and #anchors lead to a heading in it.
# Code is skipped, and so are links to other sites.
while IFS= read -r file; do
  awk '
    function target(text) {
      sub(/^[^("]*[("]/, "", text)
      sub(/[)"].*$/, "", text)
      sub(/[ \t].*$/, "", text)
      if (text != "" && text !~ /^[A-Za-z][A-Za-z0-9+.-]*:/) {
        print FNR ":" text
      }
    }
    /^[ \t]*```/ { fenced = !fenced; next }
    fenced { next }
    {
      line = $0
      gsub(/`[^`]*`/, "", line)
      while (match(line, /\]\([^)]*\)|(src|href|url)="[^"]*"/)) {
        target(substr(line, RSTART, RLENGTH))
        line = substr(line, RSTART + RLENGTH)
      }
    }
  ' "$file" >"$work/targets"
  folder=$(dirname -- "$file")
  while IFS= read -r entry; do
    link=${entry#*:}
    path=${link%%#*}
    if [ -n "$path" ]; then page="$folder/$path"; else page=$file; fi
    if [ ! -e "$page" ]; then
      echo "$file:${entry%%:*}: $link"
      continue
    fi
    case $link in
      *.md\#* | \#*)
        awk '
          /^[ \t]*```/ { fenced = !fenced; next }
          !fenced && /^#+ / {
            text = tolower($0)
            sub(/^#+ +/, "", text)
            gsub(/&/, "and", text)
            gsub(/[^a-z0-9 _-]/, "", text)
            gsub(/ +/, "-", text)
            print text
          }
        ' "$page" | grep -qxF -e "${link#*#}" || echo "$file:${entry%%:*}: $link (no such heading)"
        ;;
    esac
  done <"$work/targets"
done <"$work/markdown" >"$work/found"
report "Link or image that does not exist:" <"$work/found"

# j) A tutorial fits into one sitting.
while IFS= read -r file; do
  words=$(wc -w <"$file" | tr -d ' ')
  [ "$words" -le "$MAX_TUTORIAL_WORDS" ] || echo "$file: $words words"
done <"$work/tutorials" >"$work/found"
report "Tutorial with more than $MAX_TUTORIAL_WORDS words (split it, or move details to a guide):" \
  <"$work/found"

# k) Diagrams work offline and cannot run code. The SVG namespace is a name, not a download.
while IFS= read -r file; do
  LC_ALL=C sed 's|"http://www\.w3\.org/2000/svg"|""|g' "$file" |
    LC_ALL=C grep -niE '<script|foreignObject|https?://' |
    sed "s|^|$file:|" || true
done <"$work/svg" >"$work/found"
report "SVG with a script, foreignObject or outside address:" <"$work/found"

# l) GitBook only sees the files inside a space, so the Home space has its own copy of a diagram.
for file in docs/home/.gitbook/assets/*.svg; do
  [ -e "$file" ] || continue
  original="docs/documentation/.gitbook/assets/$(basename -- "$file")"
  cmp -s "$original" "$file" || echo "$file differs from $original"
done >"$work/found"
report "Diagram copy out of date:" <"$work/found"

if [ -s "$problems" ]; then
  echo "Docs and vendordep checks failed." >&2
  cat "$problems" >&2
  exit 1
fi
echo "Docs and vendordep checks passed ($(wc -l <"$work/ascii-files" | tr -d ' ') files)."
