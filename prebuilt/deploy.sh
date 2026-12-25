#!/usr/bin/env bash
# One-click deployment of the prebuilt simple-nic kit (bit.bin + dtbo + shell.json
# + matching nkl_nic.ko) to a Xilinx Kria KR260.
#
# Usage:
#   ./prebuilt/deploy.sh [options] [user@board-host]   # from a host with ssh
#   ./prebuilt/deploy.sh --local [options]             # directly on the board
#   ./prebuilt/deploy.sh --dry-run [user@board-host]    # verify only, change nothing
#
# Options:
#   --local       run directly on a KR260 board (no ssh/scp needed)
#   --dry-run     verify checksums and driver/kernel compatibility only;
#                 never unloads drivers, never runs xmutil or insmod
#   --no-driver   deploy PL firmware only (skip nkl_nic.ko handling)
#   --key PATH    ssh private key (or set KRIA_KEY env; default: ssh-agent/default keys)
#   -h, --help    show this help
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KIT_FILES=(simple_nic.bit.bin simple_nic.dtbo shell.json nkl_nic.ko SHA256SUMS)

LOCAL=0
DRY_RUN=0
NO_DRIVER=0
KRIA_KEY="${KRIA_KEY:-}"
TARGET=""

while [ $# -gt 0 ]; do
    case "$1" in
        --local) LOCAL=1; shift ;;
        --dry-run) DRY_RUN=1; shift ;;
        --no-driver) NO_DRIVER=1; shift ;;
        --key) KRIA_KEY="${2:?--key needs a path}"; shift 2 ;;
        -h|--help)
            cat <<'EOF'
Usage:
  ./prebuilt/deploy.sh [options] [user@board-host]   # deploy over ssh from a host
  ./prebuilt/deploy.sh --local [options]             # deploy directly on the board

Options:
  --local       run directly on a KR260 board (no ssh/scp needed)
  --dry-run     verify checksums and driver/kernel compatibility only;
                never unloads drivers, never runs xmutil or insmod
  --no-driver   deploy PL firmware only (skip nkl_nic.ko handling)
  --key PATH    ssh private key (or KRIA_KEY env; default: ssh-agent/default keys)
  -h, --help    show this help

Default board target: KRIA_HOST env or ubuntu@kria.local.
EOF
            exit 0 ;;
        -*) echo "unknown option: $1" >&2; exit 2 ;;
        *) TARGET="$1"; shift ;;
    esac
done

# Verify checksums locally before pushing anything to the board.
(
    cd "$DIR"
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum -c SHA256SUMS
    else
        shasum -a 256 -c SHA256SUMS
    fi
) || { echo "error: prebuilt checksum verification failed" >&2; exit 1; }

# Write the self-contained board-side installer to a local temp file.
STAGE_LOCAL="$(mktemp -d /tmp/simple-nic-pkg.XXXXXX)"
cleanup_local() { rm -rf "$STAGE_LOCAL"; }
trap cleanup_local EXIT

cat > "$STAGE_LOCAL/board_install.sh" <<'EOF'
#!/usr/bin/env bash
# Runs ON the KR260 board. $1 is a dedicated temp copy directory (deleted on exit).
set -euo pipefail
RDIR="$1"
DRY_RUN="$2"
NO_DRIVER="$3"

if [ "${RDIR}" = "/" ] || [ "${RDIR}" = "." ]; then
    echo "refusing unsafe RDIR: $RDIR" >&2; exit 1
fi
trap 'case "$RDIR" in /tmp/simple-nic-kit.*) rm -rf "$RDIR" ;; esac' EXIT

cd "$RDIR"
if [ "$(uname -m)" != "aarch64" ]; then
    echo "error: target architecture is $(uname -m), expected KR260 aarch64" >&2
    exit 1
fi
sha256sum -c SHA256SUMS

KO=""
if [ "$NO_DRIVER" -eq 0 ]; then
    if [ -f nkl_nic.ko ]; then
        KV="$(modinfo -F vermagic nkl_nic.ko 2>/dev/null || strings nkl_nic.ko | sed -n 's/^vermagic=//p')"
        if [ "${KV%% *}" = "$(uname -r)" ]; then
            KO="$RDIR/nkl_nic.ko"
            echo "prebuilt nkl_nic.ko matches running kernel: $KV"
        else
            echo "prebuilt nkl_nic.ko vermagic ($KV) differs from running kernel ($(uname -r))"
        fi
    fi
    # Rebuild on board if needed (before touching PL or the loaded module).
    if [ -z "$KO" ] && [ -f nkl_nic.c ] && [ -f Makefile ]; then
        if [ ! -d "/lib/modules/$(uname -r)/build" ]; then
            echo "error: kernel headers missing (/lib/modules/$(uname -r)/build); install headers and re-run" >&2
            exit 1
        fi
        echo "building nkl_nic.ko on board for $(uname -r)..."
        make -C "$RDIR"
        KO="$RDIR/nkl_nic.ko"
    fi
    if [ -z "$KO" ]; then
        echo "error: no matching nkl_nic.ko available (driver source also missing). PL untouched." >&2
        exit 1
    fi
fi

if [ "$DRY_RUN" -eq 1 ]; then
    echo "[dry-run] OK: kit checksums valid, PL files present, driver ready (${KO:-skipped})."
    echo "[dry-run] no modules removed/inserted and xmutil was not run."
    exit 0
fi

# Safe reload order (see README hardware gotcha #17):
#   unload driver -> unload PL overlay -> install firmware -> load PL -> insmod driver
if [ "$NO_DRIVER" -eq 0 ] && grep -q '^nkl_nic ' /proc/modules; then
    echo "unloading loaded nkl_nic module..."
    sudo rmmod nkl_nic
fi

echo "unloading any active PL overlay (xmutil unloadapp)..."
sudo xmutil unloadapp || true

echo "installing firmware into /lib/firmware/xilinx/simple_nic/..."
sudo mkdir -p /lib/firmware/xilinx/simple_nic
sudo install -m 644 simple_nic.bit.bin simple_nic.dtbo shell.json /lib/firmware/xilinx/simple_nic/

echo "loading PL via xmutil loadapp simple_nic..."
sudo xmutil loadapp simple_nic
sudo xmutil listapps

if [ "$NO_DRIVER" -eq 0 ]; then
    echo "inserting $(basename "$KO")..."
    sudo insmod "$KO"
    sleep 2
    lsmod | grep nkl_nic
    ip -br link || true
    echo "--- recent kernel messages (verify probe success) ---"
    sudo dmesg | tail -n 20
    cat <<'NOTE'

PL and driver are loaded. Reminder (see README): bringing the link up needs
the MTU/peer routes from your NetworkManager profile, not just `ip link up`.
NOTE
else
    echo "PL firmware loaded (driver skipped via --no-driver)."
fi
EOF
chmod +x "$STAGE_LOCAL/board_install.sh"

# Populate the staging payload (kit + board script + driver source if available).
cp "${KIT_FILES[@]/#/$DIR/}" "$STAGE_LOCAL/"
if [ -f "$DIR/../driver/nkl_nic.c" ] && [ -f "$DIR/../driver/Makefile" ]; then
    cp "$DIR/../driver/nkl_nic.c" "$DIR/../driver/Makefile" "$STAGE_LOCAL/"
    echo "bundled current driver source for on-board rebuild fallback"
else
    echo "driver/ source not found next to prebuilt/; relying on prebuilt nkl_nic.ko"
fi

if [ "$LOCAL" -eq 1 ]; then
    LOCAL_RUN="$(mktemp -d /tmp/simple-nic-kit.XXXXXX)"
    # Copy payload into a fresh /tmp/simple-nic-kit.* dir owned by us (safe cleanup).
    cp "$STAGE_LOCAL"/* "$LOCAL_RUN/"
    cp "$STAGE_LOCAL/board_install.sh" "$LOCAL_RUN/board_install.sh"
    rm -rf "$STAGE_LOCAL"
    trap - EXIT
    bash "$LOCAL_RUN/board_install.sh" "$LOCAL_RUN" "$DRY_RUN" "$NO_DRIVER"
    exit $?
fi

TARGET="${TARGET:-${KRIA_HOST:-ubuntu@kria.local}}"
SSH_OPTS=()
if [ -n "$KRIA_KEY" ]; then
    SSH_OPTS+=(-i "$KRIA_KEY")
fi

echo "uploading prebuilt kit to $TARGET ..."
RDIR="$(ssh "${SSH_OPTS[@]}" "$TARGET" 'mktemp -d /tmp/simple-nic-kit.XXXXXX')"
scp "${SSH_OPTS[@]}" "$STAGE_LOCAL"/* "$TARGET:$RDIR/"
echo "running installer on $TARGET (sudo may prompt for board password)..."
SSH_TTY=()
if [ -t 0 ]; then SSH_TTY=(-t); fi
ssh "${SSH_TTY[@]}" "${SSH_OPTS[@]}" "$TARGET" "bash $RDIR/board_install.sh '$RDIR' '$DRY_RUN' '$NO_DRIVER'"
