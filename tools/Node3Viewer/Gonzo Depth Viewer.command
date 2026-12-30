#!/bin/zsh
cd "${0:A:h}" || exit 1
for py in /Library/Frameworks/Python.framework/Versions/3.14/bin/python3 python3; do
  if "$py" -c 'import tkinter,serial' 2>/dev/null; then
    exec "$py" viewer.py
  fi
done
echo 'Install Python 3 with Tk and run python3 -m pip install pyserial'
read -k 1
