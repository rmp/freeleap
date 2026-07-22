# Linux

`70-freeleap.rules` grants device access via the systemd `uaccess` mechanism:

```sh
sudo cp 70-freeleap.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Full guide (why `70-`, headless machines, troubleshooting):
[docs/platform-linux.md](../../docs/platform-linux.md).
