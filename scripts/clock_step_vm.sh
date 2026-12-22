#!/bin/bash
# Runs clock_step_transport.py with REAL clock_settime() steps, in a throwaway
# virtual machine, so that this computer's clock is never touched.
#
#   scripts/clock_step_vm.sh results/clock_step_transport_vm.json [repeats]
#
# The VM boots this computer's kernel version and mounts /usr, /opt/ros and this
# checkout read-only. It has no network card. Needs a built workspace, KVM,
# qemu-system-x86_64, busybox and cc. /boot/vmlinuz is often readable by root
# only: then unpack the linux-image package of the same version and set KERNEL.
set -euo pipefail

out="$(realpath -m "${1:?usage: clock_step_vm.sh OUTPUT.json [repeats]}")"
repeats="${2:-3}"
repo="$(cd "$(dirname "$0")/.." && pwd)"
case "$repo" in /tmp/*|/run/*|/dev/*) echo "move the checkout: the VM mounts over ${repo%/*}" >&2; exit 1;; esac
kernel="${KERNEL:-/boot/vmlinuz-$(uname -r)}"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

root="$work/root"
mkdir -p "$root"/{bin,dev,etc,proc,sys,run,tmp,usr,opt/ros,modules} "$root$repo" "$work/share"
cp "$(command -v busybox)" "$root/bin/busybox"
cp -r /etc/ld.so.cache /etc/passwd /etc/group /etc/alternatives "$root/etc/"
echo "127.0.0.1 localhost" > "$root/etc/hosts"
i=0
for module in 9pnet_virtio 9p; do
    modprobe --show-depends "$module" | awk '$1 == "insmod" {print $2}' | while read -r ko; do
        [ -e "$root/modules/seen-$(basename "$ko")" ] && continue
        touch "$root/modules/seen-$(basename "$ko")"
        i=$(find "$root/modules" -name '[0-9]*' | wc -l)
        cp "$ko" "$root/modules/$(printf %02d "$i")-$(basename "$ko")"
    done
done

cat > "$root/init" <<EOF
#!/bin/busybox sh
b=/bin/busybox
\$b mount -t proc proc /proc; \$b mount -t sysfs sys /sys; \$b mount -t devtmpfs dev /dev
\$b mkdir -p /dev/shm /dev/pts /share
\$b mount -t tmpfs tmpfs /dev/shm; \$b mount -t tmpfs tmpfs /tmp; \$b mount -t tmpfs tmpfs /run
\$b ln -s /proc/self/fd /dev/fd
for m in /modules/[0-9]*; do \$b insmod "\$m" || echo "insmod \$m failed"; done
opts=trans=virtio,version=9p2000.L,msize=512000
\$b mount -t 9p -o ro,\$opts,cache=loose usr /usr
\$b mount -t 9p -o ro,\$opts,cache=loose ros /opt/ros
\$b mount -t 9p -o ro,\$opts,cache=loose repo "$repo"
\$b mount -t 9p -o rw,\$opts share /share
for d in lib lib64 sbin; do \$b ln -s usr/\$d /\$d; done
\$b ip link set lo up; \$b ip route add 224.0.0.0/4 dev lo
\$b touch /run/helix-clock-step-vm
export HOME=/tmp PATH=/usr/bin:/usr/sbin:/bin PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=/tmp/log
/usr/bin/bash /share/run.sh > /share/log 2>&1
\$b sync; \$b poweroff -f
EOF
chmod +x "$root/init"

code="$(git -C "$repo" rev-parse --short HEAD) or its child commit"
experiment="python3 scripts/clock_step_transport.py --real-clock --cpus 0,1 \
    --repeat $repeats --code '$code' --out /share/result.json"
cat > "$work/share/run.sh" <<EOF
cd "$repo"
. /opt/ros/humble/setup.bash
. install/setup.bash
uname -r; date
${VM_COMMAND:-$experiment}
EOF

(cd "$root" && find . | "$root/bin/busybox" cpio -o -H newc 2>/dev/null | gzip -1) > "$work/initrd"
share() { echo "-virtfs local,path=$1,mount_tag=$2,security_model=none,multidevs=remap$3"; }
# shellcheck disable=SC2046
qemu-system-x86_64 -enable-kvm -cpu host -smp 2 -m 2500 -nodefaults -no-reboot -display none \
    -serial file:"$work/console" -nic none \
    -kernel "$kernel" -initrd "$work/initrd" -append "console=ttyS0 quiet panic=-1" \
    $(share /usr usr ,readonly=on) $(share /opt/ros ros ,readonly=on) \
    $(share "$repo" repo ,readonly=on) $(share "$work/share" share "")

cat "$work/share/log" || tail -20 "$work/console"
if [ -s "$work/share/result.json" ]; then
    cp "$work/share/result.json" "$out"
fi
