#!/usr/bin/env python3
"""Gonzo · Node 3 USB depth viewer. Never sends serial commands."""
import csv
import glob
import math
import os
import re
import sys
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from collections import deque
from dataclasses import dataclass
from datetime import datetime

try:
    import serial
except ImportError:
    serial = None

BG, CARD, TILE, LINE = '#101417', '#191f23', '#242c31', '#35414a'
WHITE, MUTED, LIME, GOLD = '#f0f5f5', '#a4b3ba', '#bffa61', '#ffd466'
SANS, MONO = 'Helvetica Neue', 'Menlo'
PALETTE = ((255,91,68),(255,179,61),(247,226,91),(107,221,166),
           (41,189,216),(41,126,196),(57,73,155),(53,41,101))


def ports():
    return sorted((p for p in glob.glob('/dev/cu*') if not os.path.isdir(p)),
                  key=lambda p: ('usbmodem' not in p.lower(), 'usb' not in p.lower(), p))


@dataclass(frozen=True)
class Frame:
    ms: int
    seq: int
    read_us: int
    values: tuple


class Parser:
    header = re.compile(r'\[GRID\]\s+(\d+) ms seq=(\d+) good=(\d+)/64 read=(\d+) us.*')
    tilt = re.compile(r'\[IMU2\] roll=([-\d.]+) pitch=([-\d.]+).*')
    def __init__(self):
        self.partial = b''
        self.pending = None
        self.errors = 0
        self.info = ''
        self.angles = None
        self.angle_time = 0

    def feed(self, data):
        lines = (self.partial + data).split(b'\n')
        self.partial = lines.pop()
        if len(self.partial)>1024:
            self.partial = b''
            self.pending = None
            self.errors += 1
        for raw in lines:
            line = raw.decode('ascii','replace').strip()
            if not line:
                continue
            if len(line)>512:
                self.pending = None
                self.errors += 1
                continue
            h = self.header.fullmatch(line)
            if h:
                self.errors += int(self.pending is not None)
                self.pending = tuple(map(int,h.groups()))
                self.values = []
                continue
            if self.pending:
                parts = line.split()
                if len(parts)==8 and all(v=='--' or (v.isdecimal() and len(v)<=5) for v in parts):
                    self.values.extend(None if v=='--' else int(v) for v in parts)
                    if len(self.values)==64:
                        ms,seq,good,us = self.pending
                        self.pending = None
                        if sum(v is not None for v in self.values)==good:
                            yield Frame(ms,seq,us,tuple(self.values))
                        else:
                            self.errors += 1
                    continue
                self.pending = None
                self.errors += 1
            if line.startswith('[Node3]'):
                self.info = '   '.join(w for w in line.split() if w.startswith(('FW=','faults=')))
            tilt = self.tilt.fullmatch(line)
            if tilt:
                try:
                    self.angles = tuple(map(float,tilt.groups()))
                    self.angle_time = time.monotonic()
                except ValueError:
                    self.angles = None


def layout(rotation, mirror):
    rows = [list(range(i,i+8)) for i in range(0,64,8)]
    for _ in range(rotation%4):
        rows = list(zip(*rows[::-1]))
    return [i for row in rows for i in (row[::-1] if mirror else row)]


def color(mm,limit):
    if mm is None:
        return TILE, '#6b7983'
    x = max(0,min(1,mm/limit))*(len(PALETTE)-1)
    i = min(len(PALETTE)-2,int(x))
    rgb = tuple(round(a+(b-a)*(x-i)) for a,b in zip(PALETTE[i],PALETTE[i+1]))
    return '#%02x%02x%02x'%rgb, BG if sum(a*b for a,b in zip(rgb,(.299,.587,.114)))>140 else WHITE


def simulated(t):
    x,y = 3.5+2.7*math.sin(t),3.5+2*math.cos(t*1.3)
    return Frame(round(t*1000),int(t*5)%255,0,tuple(
        None if i in (0,7,55,56) else int(min(920,70+math.hypot(i%8-x,i//8-y)*165))
        for i in range(64)))


def label(parent,txt='',size=13,fg=WHITE,bg=CARD,font=SANS,bold=False,**kw):
    return tk.Label(parent,text=txt,fg=fg,bg=bg,font=(font,size,'bold' if bold else 'normal'),
                    bd=0,padx=0,pady=0,**kw)


def button(parent,title,fn,accent=False):
    b=label(parent,title,13,BG if accent else WHITE,LIME if accent else '#303a42',
            bold=True,cursor='hand2',takefocus=1)
    b.config(padx=12,pady=9,highlightthickness=1,highlightcolor=LIME,highlightbackground=BG)
    b.bind('<ButtonRelease-1>',lambda e:fn() if 0<=e.x<b.winfo_width() and 0<=e.y<b.winfo_height() else None)
    b.bind('<Return>',lambda e:fn())
    b.bind('<space>',lambda e:fn())
    return b


class Viewer:
    def __init__(self,root):
        self.root=root
        root.title('Gonzo  •  Node 3 Depth Viewer')
        root.configure(bg=BG)
        root.geometry('1000x780')
        root.minsize(850,670)
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.device=None
        self.demo=False
        self.rotation=0
        self.mirror=False
        self.limit=1000
        self.zone=None
        self.message='Select a serial port, then click Connect.'
        self.clear()
        head=tk.Frame(root,bg=BG)
        head.pack(fill='x',padx=24,pady=(18,14))
        label(head,'GONZO',22,LIME,BG,bold=True).pack(side='left')
        label(head,'  /  Node 3    Depth viewer',17,WHITE,BG,bold=True).pack(side='left')
        self.status=label(head,'DISCONNECTED',12,MUTED,BG,MONO,True)
        self.status.pack(side='right')
        bar=tk.Frame(root,bg=CARD,padx=12,pady=10)
        bar.pack(fill='x',padx=22)
        self.port=ttk.Combobox(bar,state='readonly',font=(MONO,12),width=30)
        self.port.pack(side='left',fill='x',expand=True,padx=(0,8))
        self.refresh()
        button(bar,'Rescan',self.refresh).pack(side='left')
        self.connect_btn=button(bar,'Connect',self.connect,True)
        self.connect_btn.pack(side='left',padx=8)
        self.demo_btn=button(bar,'Demo',self.toggle_demo)
        self.demo_btn.pack(side='left')
        self.pause_btn=button(bar,'Freeze',self.freeze)
        self.pause_btn.pack(side='left',padx=8)
        button(bar,'Save CSV',self.save).pack(side='left')
        self.footer=label(root,self.message,12,MUTED,BG,MONO,anchor='w')
        self.footer.pack(side='bottom',fill='x',padx=22,pady=(8,14))
        main=tk.Frame(root,bg=BG)
        main.pack(fill='both',expand=True,padx=22,pady=(14,0))
        side=tk.Frame(main,bg=CARD,padx=18,pady=15,width=278)
        side.pack(side='right',fill='y',padx=(14,0))
        side.pack_propagate(False)
        self.canvas=tk.Canvas(main,bg=CARD,bd=0,highlightthickness=0)
        self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Configure>',self.draw)
        self.canvas.bind('<Motion>',self.hover)
        self.canvas.bind('<Leave>',lambda e:self.pick(None))
        self.stats={}
        def heading(txt):
            label(side,txt,11,LIME,CARD,MONO,True).pack(anchor='w',pady=(0,6))
        def stat(name):
            row=tk.Frame(side,bg=CARD)
            row.pack(fill='x',pady=3)
            label(row,name,13,MUTED).pack(side='left')
            self.stats[name]=label(row,'—',13,WHITE,CARD,MONO,True)
            self.stats[name].pack(side='right')
        def rule():
            tk.Frame(side,height=1,bg=LINE).pack(fill='x',pady=11)
        heading('FRAME  /  64 ZONES')
        for k in ('Valid','Nearest','Farthest','Frame rate','Read time','Roll','Pitch'): stat(k)
        rule()
        heading('DISTANCE  /  MM')
        self.legend=tk.Canvas(side,height=37,bg=CARD,bd=0,highlightthickness=0)
        self.legend.pack(fill='x')
        scales=tk.Frame(side,bg=CARD)
        scales.pack(fill='x',pady=(2,0))
        self.scales={}
        for v in (500,1000,2000,4000):
            b=button(scales,('%g m'%(v/1000)),lambda n=v:self.scale(n))
            b.config(padx=4,pady=6)
            b.pack(side='left',expand=True,fill='x')
            self.scales[v]=b
        rule()
        heading('VIEW ORIENTATION')
        line=tk.Frame(side,bg=CARD)
        line.pack(fill='x')
        for txt,fn in [('Rotate',self.rotate),('Mirror',self.flip),('Raw',self.raw)]:
            b=button(line,txt,fn)
            b.config(padx=6,pady=6)
            b.pack(side='left',expand=True,fill='x')
        self.orientation=label(side,'',12,MUTED,CARD,MONO)
        self.orientation.pack(anchor='w',pady=(7,0))
        self.scale(self.limit)
        self.root.after(30,self.tick)

    def clear(self):
        self.parser=Parser()
        self.latest=self.held=None
        self.times=deque(maxlen=10)
        self.last=0
        self.hold_angles=None
        self.started=time.monotonic()

    def refresh(self):
        if self.device:return
        names=ports()
        self.port['values']=names
        if self.port.get() not in names:self.port.set(names[0] if names else '')

    def connect(self):
        if self.device:
            self.disconnect('Disconnected.')
            return
        name=self.port.get()
        if name not in ports():
            self.message='Select an available port. Use Rescan after plugging in the Feather.'
            return
        if serial is None:
            self.message='Install pyserial with python3 -m pip install pyserial'
            return
        self.demo=False
        self.clear()
        try:
            self.device=serial.Serial(name,115200,timeout=0,exclusive=True)
            self.device.reset_input_buffer()
            self.port.config(state='disabled')
            self.message='Waiting for [GRID] data at 115200 baud…'
        except (OSError,ValueError) as exc:
            self.disconnect('Cannot open port. Close Serial Monitor. '+str(exc))
        self.draw()

    def disconnect(self,why):
        if self.device:
            try:self.device.close()
            except OSError:pass
        self.device=None
        self.port.config(state='readonly')
        self.demo=False
        self.clear()
        self.message=why
        self.draw()

    def close(self):
        if self.device:self.device.close()
        self.root.destroy()

    def toggle_demo(self):
        if self.device:
            self.message='Disconnect to start demo.'
            return
        self.demo=not self.demo
        self.clear()
        self.message='Demo stopped.' if not self.demo else 'Simulated data'
        self.draw()

    def scale(self,v):
        self.limit=v
        for n,b in self.scales.items(): b.config(bg=LIME if n==v else LINE,fg=BG if n==v else WHITE)
        c=self.legend
        c.delete('all')
        for i in range(115):
            c.create_rectangle(i*2,0,i*2+2,11,fill=color(v*i/114,v)[0],outline='')
        for x,txt,a in [(0,'0','w'),(115,str(v//2),'center'),(230,str(v)+'+','e')]:
            c.create_text(x,24,text=txt,anchor=a,font=(MONO,11),fill=MUTED)
        self.draw()

    def rotate(self):
        self.rotation=(self.rotation+1)%4
        self.draw()

    def flip(self):
        self.mirror=not self.mirror
        self.draw()

    def raw(self):
        self.rotation=0
        self.mirror=False
        self.draw()

    def frame(self):
        return self.held or (self.latest if time.monotonic()-self.last<1 else None)

    def angles(self):
        if self.held:return self.hold_angles
        return self.parser.angles if time.monotonic()-self.parser.angle_time<2.5 else None

    def freeze(self):
        if self.held:self.held=None
        else:
            self.hold_angles=self.angles()
            self.held=self.frame()
        self.draw()

    def save(self):
        f=self.frame()
        if f is None:
            messagebox.showinfo('No depth frame','Connect to Node 3 or start Demo first.')
            return
        order=layout(self.rotation,self.mirror)
        angles=self.angles() or ('','')
        source='DEMO' if self.demo else self.port.get()
        name=filedialog.asksaveasfilename(defaultextension='.csv',
            initialfile=datetime.now().strftime('gonzo-grid-%Y%m%d-%H%M%S.csv'))
        if not name:return
        try:
            with open(name,'w',newline='') as out:
                w=csv.writer(out)
                w.writerow(['source','ms','seq','row','col','raw_index','distance_mm','last_roll_deg','last_pitch_deg'])
                for i,z in enumerate(order):
                    w.writerow([source,f.ms,f.seq,i//8,i%8,z,f.values[z],*angles])
        except OSError as e:messagebox.showerror('Could not save',str(e))

    def hover(self,e):
        if not hasattr(self,'cell'):return
        col=int((e.x-self.x)//self.cell)
        row=int((e.y-self.y)//self.cell)
        self.pick(row*8+col if 0<=row<8 and 0<=col<8 else None)

    def pick(self,z):
        if z!=self.zone:
            self.zone=z
            self.draw()

    def draw(self,event=None):
        c=self.canvas
        width,height=c.winfo_width(),c.winfo_height()
        if min(width,height)<100:return
        c.delete('all')
        self.cell=cell=min((width-38)//8,(height-68)//8)
        self.x=(width-8*cell)//2
        self.y=(height-8*cell)//2
        f=self.frame()
        order=layout(self.rotation,self.mirror)
        self.orientation.config(text=f'{self.rotation*90}° clockwise'+('  ·  mirrored' if self.mirror else ''))
        title='VL53L5CX   /   8 × 8'
        if self.zone is not None:
            title+=f'    ZONE {order[self.zone]:02d}'
        c.create_text(self.x,17,text=title,font=(MONO,12,'bold'),anchor='w',fill=WHITE)
        c.create_text(self.x+cell*8,17,text=f'SEQ {f.seq:03d}' if f else 'NO FRAME',font=(MONO,12),anchor='e',fill=MUTED)
        for i,z in enumerate(order):
            x,y=self.x+(i%8)*cell,self.y+(i//8)*cell
            mm=f.values[z] if f else None
            bg,fg=color(mm,self.limit)
            c.create_rectangle(x+2,y+2,x+cell-2,y+cell-2,fill=bg,
                               outline=WHITE if self.zone==i else '',width=2)
            c.create_text(x+cell/2,y+cell/2,text='—' if mm is None else str(mm),
                          font=(MONO,max(11,min(22,int(cell*.26))),'bold'),fill=fg)
        hint='Near  →  Far     /     —  No valid return'
        if self.zone is not None and f:
            value=f.values[order[self.zone]]
            hint=f'Row {self.zone//8}   Col {self.zone%8}   /   '+('No valid return' if value is None else str(value)+' mm')
        c.create_text(width/2,height-16,text=hint,fill=MUTED,font=(MONO,11))

    def tick(self):
        now=time.monotonic()
        old=self.latest
        if self.device:
            try:
                if not os.path.exists(self.device.port):raise OSError('Device removed')
                data=self.device.read(16384)
                for f in self.parser.feed(data):
                    self.latest=f
                    self.times.append(now)
                    self.last=now
            except (OSError,ValueError) as exc:
                self.disconnect('Port unavailable. Rescan and reconnect. '+str(exc))
        elif self.demo and now-self.last>=.2:
            self.latest=simulated(now-self.started)
            self.last=now
            self.times.append(now)
        f=self.frame()
        if (not self.held and old is not self.latest) or (f is None and getattr(self,'had_frame',False)):self.draw()
        self.had_frame=f is not None
        status='DEMO' if self.demo else 'LIVE' if self.device else 'DISCONNECTED'
        if self.device and not self.latest:status='WAITING'
        if self.device and self.latest and now-self.last>=1:status='STALE'
        if self.held:status+='  /  FROZEN'
        self.status.config(text=status,fg=LIME if status=='LIVE' else GOLD if status!='DISCONNECTED' else MUTED)
        self.pause_btn.config(text='Resume' if self.held else 'Freeze')
        self.connect_btn.config(text='Disconnect' if self.device else 'Connect')
        self.demo_btn.config(text='End demo' if self.demo else 'Demo')
        values=[v for v in f.values if v is not None] if f else []
        span=self.times[-1]-self.times[0] if len(self.times)>1 else 0
        angles=self.angles()
        for key,v in zip(self.stats,[
            f'{len(values)} / 64' if f else '—',
            f'{min(values)} mm' if values else '—', f'{max(values)} mm' if values else '—',
            f'{(len(self.times)-1)/span:.1f} Hz' if span and now-self.last<1 else '—',
            f'{f.read_us/1000:.1f} ms' if f and f.read_us else '—',
            *((f'{x:+.1f}°' for x in angles) if angles else ('—','—'))]):
            self.stats[key].config(text=v)
        note=self.message
        if self.device:
            note=f'{self.parser.info}   Dropped grids: {self.parser.errors}'
            if not self.latest:note='Waiting for Node 3 [GRID] packets…   '+self.parser.info
            elif now-self.last>=1:note='No new grid. Check USB and ToF connection.   '+self.parser.info
        elif self.demo:note='DEMO   /   Simulated depth. No USB connection.'
        self.footer.config(text=note[:100])
        self.root.after(40,self.tick)


if __name__=='__main__':
    root=tk.Tk()
    viewer=Viewer(root)
    if len(sys.argv)==3 and sys.argv[1]=='--port' and sys.argv[2] in ports():
        viewer.port.set(sys.argv[2])
        root.after(100,viewer.connect)
    root.mainloop()
