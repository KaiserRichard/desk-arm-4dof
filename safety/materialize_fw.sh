#!/usr/bin/env bash
set -eEuo pipefail
export LC_ALL=C GIT_OPTIONAL_LOCKS=0 GIT_NO_LAZY_FETCH=1 GIT_TERMINAL_PROMPT=0
root=$(cd -- "$(dirname -- "$0")" && pwd -P)
pinned=f865df099ad6d174cf2f1e6d76a10f30c2bbb769

fail() { printf 'materialize: %s\n' "$*" >&2; exit 1; }
trap 'fail "command failed at line $LINENO"' ERR
[[ $# == 3 ]] || fail 'usage: materialize_fw.sh ABS_ARM_SOURCE ABS_WBR_CHECKOUT NEW_REPLAY_NAME'
[[ $1 == /* && $2 == /* && $3 =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || fail 'absolute inputs and a simple replay name required'
arm=$1/fw
wbr=$2
replay=$root/.replay/$3
historical=$arm/WBR_REUSED.sha256
public=$root/WBR_PUBLIC.sha256
source_paths=(CMakeLists.txt WBR_REUSED.sha256 firmware target tests tools)
[[ ! -L $root/.replay ]] || fail 'scratch parent must not be a symlink'
mkdir -p -- "$root/.replay"
mkdir -m 700 -- "$replay" 2>/dev/null || fail 'replay directory must be fresh'
mkdir -- "$replay/fw"
export TMPDIR=$replay
blob=$(mktemp "$replay/.pinned.XXXXXXXX")
trap 'rm -f -- "$blob"' EXIT

[[ $(git --no-replace-objects -C "$wbr" rev-parse HEAD 2>/dev/null) == "$pinned" ]] || fail 'WBR checkout HEAD is not the required pin'
printf 'wbr_head=%s [COMPUTED]\n' "$pinned"
cmp -s <(cut -d '*' -f 2 "$historical") <(cut -d '*' -f 2 "$public") || fail 'manifest paths/order differ'
mapfile -t names < <(cut -d '*' -f 2 "$public")
[[ ${#names[@]} == 9 ]] || fail 'unexpected manifest entry count'
for name in "${names[@]}"; do
    [[ $name =~ ^[A-Za-z0-9_.-]+$ && $name != . && $name != .. ]] || fail 'invalid manifest path'
done
(cd "$arm/firmware" && sha256sum --strict -c "$historical" >/dev/null 2>&1) || fail 'original arm does not match historical manifest'
printf 'original_arm_historical_manifest=%s/%s [COMPUTED]\n' "${#names[@]}" "${#names[@]}"

cp -a -- "${source_paths[@]/#/$arm/}" "$replay/fw/" 2>/dev/null || fail 'cannot copy original arm sources'
[[ -z $(find "$replay/fw" -type l -print -quit) ]] || fail 'copied firmware contains a symlink'
patch --silent --batch --forward --fuzz=0 --no-backup-if-mismatch -p1 -d "$replay/fw" < "$root/diff.patch" >/dev/null 2>&1 || fail 'arm patch rejected at zero fuzz'
(cd "$replay/fw/firmware" && sha256sum --strict -c "$historical" >/dev/null 2>&1) || fail 'arm patch modified historical reused blobs'
cmp -s "$replay/fw/WBR_REUSED.sha256" "$historical" || fail 'arm patch modified historical manifest'
printf 'arm_patch_forward_exit=0 fuzz=0 [COMPUTED]\n'

for name in "${names[@]}"; do
    git --no-replace-objects -C "$wbr" cat-file blob "$pinned:firmware/firmware/$name" > "$blob" 2>/dev/null || fail "pinned blob unavailable: $name"
    cmp -s "$blob" "$wbr/firmware/firmware/$name" || fail "checkout differs from pinned blob: $name"
    case $name in
        damiao_mit.c|damiao_mit.h|DM_JUMP_LICENSE.txt)
            cmp -s "$blob" "$replay/fw/firmware/$name" && fail "expected changed upstream blob: $name"
            cp -- "$wbr/firmware/firmware/$name" "$replay/fw/firmware/$name"
            printf 'refresh=%s [COMPUTED]\n' "$name"
            ;;
        *) cmp -s "$blob" "$replay/fw/firmware/$name" || fail "unapproved upstream difference: $name" ;;
    esac
    cmp -s "$replay/fw/firmware/$name" "$wbr/firmware/firmware/$name" || fail "materialization differs from checkout: $name"
    printf 'pinned_blob_and_direct_checkout_match=%s [COMPUTED]\n' "$name"
done
printf 'checkout_pinned_blobs=%s/%s direct_wbr_matches=%s/%s [COMPUTED]\n' "${#names[@]}" "${#names[@]}" "${#names[@]}" "${#names[@]}"
(
    cd "$replay/fw/firmware"
    sha256sum -b -- "${names[@]}" > ../WBR_REUSED.sha256
    cmp -s ../WBR_REUSED.sha256 "$public" || fail 'regenerated manifest differs from public receipt'
    sha256sum --strict -c ../WBR_REUSED.sha256
) || fail 'regenerated manifest validation failed'
printf 'public_manifest_valid=%s/%s materialize_exit=0 [COMPUTED]\n' "${#names[@]}" "${#names[@]}"
