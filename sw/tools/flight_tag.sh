#!/usr/bin/env bash
#
# Tag the exact code that is uploaded to an aircraft, so flight logs (which
# carry the GIT_SHA1 of the build in AUTOPILOT_VERSION) stay traceable after
# the branch is rebased.
#
# Called by Makefile.ac after a successful `make AIRCRAFT=<ac> <target>.upload`
# (also when uploading from the Paparazzi Center). Does NOTHING unless the
# aircraft has a flight_tag attribute in conf.xml:
#
#   flight_tag="local"                                  tag, never push
#   flight_tag="origin"                                 tag, push to this git remote
#   flight_tag="git@github.com:<org>/<repo>.git"        tag, push to this URL
#
# A URL is pushed through a local remote of the same repository when there is
# one (git@host:org/repo, ssh:// and https:// forms match, .git is ignored), so
# a clone with only HTTPS access still pushes for an aircraft set up with ssh.
#
# Tags are named flight/<aircraft>/<YYYY-MM-DD>-<sha>. A clean tree tags HEAD.
# A dirty tree tags a snapshot commit (HEAD + tracked changes, parent HEAD),
# named ...-<HEADsha>-dirty-<snapsha>; the working tree is not touched.
# One tag per aircraft and code version: re-uploading the same code is a no-op.
#
# Pushing runs in the background and never delays or fails the upload. It
# pushes the flight/<aircraft>/* tags missing on the remote, so tags made offline in the field go
# out at the first upload with internet. Result: var/flight_tag_push.log.
# Never fails: problems are printed as warnings and the upload stays OK.

AIRCRAFT="$1"
TARGET="${2:-ap}"
CONF_XML=$(realpath -q "$3" 2>/dev/null)

warn() { echo "flight_tag: $*" >&2; }

cd "${PAPARAZZI_SRC:-$(dirname "$0")/../..}" 2>/dev/null || exit 0
git rev-parse --git-dir >/dev/null 2>&1 || exit 0

[ -n "$AIRCRAFT" ] && [ -f "$CONF_XML" ] || exit 0
MODE=$(python3 -c '
import sys, xml.etree.ElementTree as ET
for ac in ET.parse(sys.argv[1]).getroot().iter("aircraft"):
    if ac.get("name") == sys.argv[2]:
        print(ac.get("flight_tag", "").strip())
        break
' "$CONF_XML" "$AIRCRAFT" 2>/dev/null)
[ -n "$MODE" ] || exit 0

HEAD_SHA=$(git rev-parse HEAD) || exit 0
HEAD_SHORT=$(git rev-parse --short=10 HEAD)
BRANCH=$(git symbolic-ref --short -q HEAD || echo detached)
DATE=$(date +%Y-%m-%d)

if git diff --quiet HEAD --; then
  COMMIT=$HEAD_SHA
  SUFFIX=$HEAD_SHORT
  DIRTY=no
else
  # snapshot of HEAD + tracked changes, via a throwaway index
  TMP_INDEX=$(mktemp) || exit 0
  cp "$(git rev-parse --git-path index)" "$TMP_INDEX"
  GIT_INDEX_FILE=$TMP_INDEX git add -u . &&
    TREE=$(GIT_INDEX_FILE=$TMP_INDEX git write-tree)
  rm -f "$TMP_INDEX"
  [ -n "$TREE" ] || { warn "could not snapshot dirty tree, not tagged"; exit 0; }
  COMMIT=$(git commit-tree "$TREE" -p HEAD \
    -m "flight snapshot: $AIRCRAFT on $HEAD_SHORT + uncommitted changes") || exit 0
  SUFFIX="$HEAD_SHORT-dirty-$(git rev-parse --short=10 "$COMMIT")"
  DIRTY=yes
  warn "tree is dirty: tagging a snapshot of tracked changes (untracked files are not included)"
fi

# already tagged this exact code for this aircraft?
EXISTING=$(git tag --points-at "$COMMIT" -l "flight/$AIRCRAFT/*" | head -1)
if [ -z "$EXISTING" ] && [ $DIRTY = yes ]; then
  # same snapshot tree under another date
  for t in $(git tag -l "flight/$AIRCRAFT/*-$HEAD_SHORT-dirty-*"); do
    [ "$(git rev-parse "$t^{tree}")" = "$TREE" ] && EXISTING=$t && break
  done
fi
if [ -n "$EXISTING" ]; then
  echo "flight_tag: code already tagged as $EXISTING"
  TAG=$EXISTING
else
  TAG="flight/$AIRCRAFT/$DATE-$SUFFIX"
  git tag -a "$TAG" "$COMMIT" -m "Uploaded to $AIRCRAFT ($TARGET)

branch: $BRANCH
GIT_SHA1 in firmware: $HEAD_SHA
dirty: $DIRTY
host: $(hostname)
user: $(git config --get user.name)" || { warn "creating tag $TAG failed"; exit 0; }
  echo "flight_tag: tagged $TAG"
fi

[ "$MODE" = local ] && exit 0

# host/org/repo of a git URL, in lower case; other values unchanged
norm_url() {
  local u=${1%/}
  u=${u%.git}
  case $u in
    *://*) u=${u#*://}; u=${u#*@}; local h=${u%%/*}; u=${h%%:*}/${u#*/} ;;
    /*|.*) ;;
    *:*) u=${u#*@}; u=${u%%:*}/${u#*:} ;;
  esac
  echo "${u,,}"
}
DEST=$MODE
case $MODE in
  */*|*:*)
    WANT=$(norm_url "$MODE")
    while read -r key url; do
      if [ "$(norm_url "$url")" = "$WANT" ]; then
        DEST=${key#remote.}; DEST=${DEST%.*}
        [ "$url" = "$MODE" ] && break
      fi
    done < <(git config --get-regexp '^remote\..*\.(push)?url$')
    [ "$DEST" != "$MODE" ] && echo "flight_tag: pushing to $MODE through local remote $DEST"
    ;;
esac
LOG="${PAPARAZZI_HOME:-$PWD}/var/flight_tag_push.log"
mkdir -p "$(dirname "$LOG")" 2>/dev/null
LAST=$(grep "^$AIRCRAFT " "$LOG" 2>/dev/null | tail -1)
[ -n "$LAST" ] && echo "flight_tag: last push: $LAST"
echo "flight_tag: pushing flight/$AIRCRAFT/* to $DEST in the background (log: $LOG)"
# Only tags missing on the remote are pushed: a tag of the same name made elsewhere (other laptop, same
# code and day) is another object and would be rejected, which failed every later push. The name holds
# the commit, so the tag on the remote already points to the same code.
# detached and fully redirected, so make and the Center do not wait for it
setsid bash -c '
  export GIT_TERMINAL_PROMPT=0 GIT_SSH_COMMAND="ssh -o BatchMode=yes -o ConnectTimeout=10"
  E=/tmp/flight_tag_push.$$
  if REMOTE=$(timeout 60 git ls-remote --tags "$1" "refs/tags/flight/$2/*" 2>$E); then
    REFS=()
    for t in $(git tag -l "flight/$2/*"); do
      cut -f2 <<<"$REMOTE" | grep -qxF -e "refs/tags/$t" || REFS+=("refs/tags/$t:refs/tags/$t")
    done
    if [ ${#REFS[@]} -eq 0 ]; then
      echo "$2 $(date "+%F %T") OK to $1 (up to date)"
    elif timeout 120 git push -q "$1" "${REFS[@]}" 2>$E; then
      echo "$2 $(date "+%F %T") OK to $1 (${#REFS[@]} tags)"
    else
      echo "$2 $(date "+%F %T") FAILED to $1, retried at next upload: $(grep -m1 -iE "fatal|error|rejected" $E)"
    fi
  else
    echo "$2 $(date "+%F %T") FAILED to $1 (offline?), retried at next upload: $(grep -m1 -iE "fatal|error" $E)"
  fi >> "$3"; rm -f $E' _ "$DEST" "$AIRCRAFT" "$LOG" </dev/null >/dev/null 2>&1 &
exit 0
