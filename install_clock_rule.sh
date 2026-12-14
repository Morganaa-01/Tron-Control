#!/usr/bin/env bash
# OPTIONAL, run once in the lab, only if you want clock sync without typing the sudo password.
# Adds /etc/sudoers.d/tron-clock on the robot allowing the guest user to run ONLY
#   date -u -s @<epoch>
# as root without a password. sudo asks for the robot password once, here, in this terminal;
# nothing is stored by TRON Control. visudo checks the syntax before the file is installed.
# Undo on the robot:  sudo rm /etc/sudoers.d/tron-clock
set -euo pipefail
robot_ip=${1:?Robot IP required, e.g. bash install_clock_rule.sh 10.192.1.3}
key="$HOME/.ssh/tron_control_ed25519"
rule='guest ALL=(root) NOPASSWD: /usr/bin/date -u -s @*, /bin/date -u -s @*'
printf 'Robot %s: sudoers rule to be added:\n  %s\n' "$robot_ip" "$rule"
read -r -p 'Continue? [y/N] ' answer
case "$answer" in y|Y|i|I) ;; *) echo 'Nothing changed.'; exit 0 ;; esac
ssh -tt -i "$key" "guest@$robot_ip" "printf '%s\n' '$rule' > /tmp/tron-clock.sudoers && sudo visudo -cf /tmp/tron-clock.sudoers && sudo install -m 0440 -o root -g root /tmp/tron-clock.sudoers /etc/sudoers.d/tron-clock && rm -f /tmp/tron-clock.sudoers && sudo -n -l /usr/bin/date -u -s @0 >/dev/null && echo 'OK: rule installed / szabaly telepitve'"
