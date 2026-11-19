#!/usr/bin/env python3
"""Board console over the probe UART (115200 8N1), stdlib only.
Usage: con.py PORT LOGFILE [--wait-for TEXT] [--timeout S] [--idle S] CMD ...
Sends each CMD (one line), logs all output to LOGFILE (append) and stdout.
After the commands: reads until --wait-for TEXT appears (or --timeout), else until --idle seconds without output."""
import os, sys, termios, time, select

def opn(port):
	fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
	a = termios.tcgetattr(fd)
	a[0] = 0; a[1] = 0
	a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
	a[3] = 0
	a[4] = a[5] = termios.B115200
	a[6][termios.VMIN] = 0; a[6][termios.VTIME] = 0
	termios.tcsetattr(fd, termios.TCSANOW, a)
	termios.tcflush(fd, termios.TCIFLUSH)
	return fd

def main():
	args = sys.argv[1:]
	port, logf = args[0], args[1]
	args = args[2:]
	wait_for, timeout, idle = None, 30.0, 1.5
	cmds = []
	i = 0
	while i < len(args):
		if args[i] == "--wait-for": wait_for = args[i + 1]; i += 2
		elif args[i] == "--timeout": timeout = float(args[i + 1]); i += 2
		elif args[i] == "--idle": idle = float(args[i + 1]); i += 2
		else: cmds.append(args[i]); i += 1
	fd = opn(port)
	log = open(logf, "a")
	buf = ""
	def pump(t):
		nonlocal buf
		r, _, _ = select.select([fd], [], [], t)
		if not r:
			return False
		d = os.read(fd, 4096).decode("utf-8", "replace")
		if d:
			sys.stdout.write(d); sys.stdout.flush(); log.write(d); log.flush(); buf += d
		return bool(d)
	for c in cmds:
		log.write("\n>>> %s\n" % c)
		os.write(fd, (c + "\r\n").encode())
		t0 = time.time()
		while time.time() - t0 < 0.3:
			pump(0.05)
	t0 = time.time()
	last = time.time()
	while time.time() - t0 < timeout:
		if pump(0.1):
			last = time.time()
		if wait_for is not None:
			if wait_for in buf:
				# read the rest of the output
				end = time.time()
				while time.time() - end < idle:
					pump(0.1)
				break
		elif time.time() - last > idle:
			break
	os.close(fd)

main()
