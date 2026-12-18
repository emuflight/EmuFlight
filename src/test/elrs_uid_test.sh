#!/bin/sh
# Checks make/elrs_uid.mk: the UID derived from EXTRA_FLAGS="-D'ELRS_BINDING_PHRASE=<phrase>'".
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
WRAP=$(mktemp)
trap 'rm -f "$WRAP"' EXIT
printf 'include %s/make/elrs_uid.mk\nprint:\n\t@echo "$(ELRS_UID_BYTES)"\n' "$ROOT" > "$WRAP"

fail=0
check() { # name, expected, EXTRA_FLAGS, [extra make args]
    name=$1; want=$2; flags=$3; shift 3
    got=$(make -s -f "$WRAP" print EXTRA_FLAGS="$flags" "$@" 2>/dev/null)
    if [ "$got" != "$want" ]; then
        echo "FAIL $name: got '$got', want '$want'"
        fail=1
    fi
}

check known-vector   "0x4f,0x04,0xfd,0x82,0x21,0x55" "-DFOO -D'ELRS_BINDING_PHRASE=test' -DBAR"
check phrase-spaces  "0x9d,0xc7,0x48,0xac,0x9b,0xfb" "-D'ELRS_BINDING_PHRASE=a b'"
check no-flag        ""                               "-DFOO -DBAR"
check no-md5-tool    ""                               "-D'ELRS_BINDING_PHRASE=test'" ELRS_MD5=
warn=$(make -s -f "$WRAP" print EXTRA_FLAGS="-D'ELRS_BINDING_PHRASE=test'" ELRS_MD5= 2>&1 >/dev/null)
case $warn in *"no md5sum or md5"*) ;; *) echo "FAIL no-md5-warning: '$warn'"; fail=1 ;; esac

[ $fail = 0 ] && echo "elrs_uid: all checks passed"
exit $fail
