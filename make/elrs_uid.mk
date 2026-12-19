# Default ExpressLRS UID from EXTRA_FLAGS="-D'ELRS_BINDING_PHRASE=<phrase>'".
# The UID is the first 6 bytes of the MD5 of -DMY_BINDING_PHRASE="<phrase>", as the transmitter tools compute it.
# The phrase cannot contain a single quote or a dollar sign.

ELRS_PHRASE  := $(shell printf '%s' '$(subst ','\'',$(EXTRA_FLAGS))' | sed -n "s/.*-D'ELRS_BINDING_PHRASE=\([^']*\)'.*/\1/p")
ELRS_MD5     ?= $(shell command -v md5sum >/dev/null 2>&1 && echo md5sum || { command -v md5 >/dev/null 2>&1 && echo 'md5 -q'; })
ELRS_UID_BYTES :=

ifneq ($(ELRS_PHRASE),)
ifeq ($(strip $(ELRS_MD5)),)
$(warning ELRS_BINDING_PHRASE is set but no md5sum or md5 was found: the ExpressLRS UID stays empty)
else
ELRS_UID_BYTES := $(shell printf '%s' '-DMY_BINDING_PHRASE="$(ELRS_PHRASE)"' | $(ELRS_MD5) | cut -c1-12 | sed 's/../0x&,/g; s/,$$//')
endif
endif
