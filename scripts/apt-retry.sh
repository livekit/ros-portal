#!/bin/sh
set -eu

# Refresh metadata on each attempt because an Ubuntu mirror can publish
# package indexes and the matching .deb files at different times.
for attempt in 1 2 3 4; do
    if apt-get -o APT::Update::Error-Mode=any -o Acquire::http::No-Cache=true update &&
        apt-get "$@"; then
        exit 0
    else
        status=$?
    fi

    echo "apt-get $1 failed (attempt $attempt/4, exit $status)" >&2
    if [ "$attempt" -lt 4 ]; then
        sleep "$((attempt * 5))"
    fi
done

exit "$status"
