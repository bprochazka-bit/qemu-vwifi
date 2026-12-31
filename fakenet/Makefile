PREFIX ?= /usr/local

install:
	install -D -m 0755 fakenet.py $(DESTDIR)$(PREFIX)/lib/fakenet/fakenet.py
	install -D -m 0644 fakeweb.py $(DESTDIR)$(PREFIX)/lib/fakenet/fakeweb.py
	install -D -m 0644 fakespeed.py $(DESTDIR)$(PREFIX)/lib/fakenet/fakespeed.py
	install -D -m 0755 fakenet-ctl $(DESTDIR)$(PREFIX)/sbin/fakenet-ctl
	install -D -m 0755 fakenet-mirror $(DESTDIR)$(PREFIX)/sbin/fakenet-mirror
	install -D -m 0644 fakenet.service $(DESTDIR)/etc/systemd/system/fakenet.service
	[ -e $(DESTDIR)/etc/fakenet/fakenet.json ] || install -D -m 0644 fakenet.json.example $(DESTDIR)/etc/fakenet/fakenet.json

.PHONY: install
