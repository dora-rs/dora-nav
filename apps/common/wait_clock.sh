# wait_clock (sourced by autostart.sh): return once the clock can be trusted. The Orin has no RTC battery: until NTP
# the year is 1970, and timedatectl says NTPSynchronized=yes once synced. Where timedatectl cannot answer (no systemd,
# e.g. inside a Docker container such as the Xavier's dnx), only the year is checked, said once on stderr.
# NAV_CLOCK_MIN_YEAR (default 2026); NAV_CLOCK_POLL_S (default 2, tests use 0).
wait_clock() {
  local min=${NAV_CLOCK_MIN_YEAR:-2026} poll=${NAV_CLOCK_POLL_S:-2} sync said=""
  while :; do
    if sync=$(timedatectl show -p NTPSynchronized --value 2>/dev/null); then
      [ "$(date +%Y)" -ge "$min" ] && [ "$sync" = yes ] && return 0
    else
      if [ -z "$said" ]; then
        echo "dora-nav: timedatectl cannot answer (no systemd here?) -- checking only that the year is >= $min" >&2
        said=1
      fi
      [ "$(date +%Y)" -ge "$min" ] && return 0
    fi
    sleep "$poll"
  done
}
