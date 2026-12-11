#!/usr/bin/env python3
"""Перевірка pendant.kicad_sch: нетлист KiCad проти pendant_parts.json і leds.csv.
   python3 verify_pendant.py            (потрібен kicad-cli)"""
import csv, json, re, subprocess, sys, collections

def tokens(s): return re.findall(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()"]+', s)
def parse(tok):
    st=[[]]
    for t in tok:
        if t=='(': st.append([])
        elif t==')': x=st.pop(); st[-1].append(x)
        else: st[-1].append(t.strip('"'))
    return st[0][0]
def find(n,k): return [c for c in n if isinstance(c,list) and c and c[0]==k]

subprocess.run(["kicad-cli","sch","export","netlist","--format","kicadsexpr","-o","/tmp/pendant.net",
                "pendant.kicad_sch"],check=True,capture_output=True)
tree=parse(tokens(open("/tmp/pendant.net").read()))
pin_net, net_nodes = {}, collections.defaultdict(list)
for n in find(find(tree,'nets')[0],'net'):
    name=find(n,'name')[0][1]
    for nd in find(n,'node'):
        ref=find(nd,'ref')[0][1]; pin=find(nd,'pin')[0][1]
        pin_net[(ref,pin)]=name; net_nodes[name].append((ref,pin))

bad=0
parts=json.load(open("pendant_parts.json"))
for p in parts:
    for pin,net in p["conn"].items():
        if pin_net.get((p["ref"],pin))!=net:
            bad+=1; print("MISMATCH",p["ref"],pin,pin_net.get((p["ref"],pin)),"!=",net)
    for pin in p["nc"]:
        if (p["ref"],pin) in pin_net and not pin_net[(p["ref"],pin)].startswith("unconnected"):
            bad+=1; print("NC подключён",p["ref"],pin,pin_net[(p["ref"],pin)])
nled=0
for r in csv.DictReader(open("leds.csv")):
    nled+=1
    if pin_net.get((r["ref"],"1"))!=r["cathode_net"] or pin_net.get((r["ref"],"2"))!=r["anode_net"]:
        bad+=1; print("LED mismatch",r["ref"])
print("компонентів проверено: %d, LED: %d, ошибок: %d"%(len(parts),nled,bad))
single=[n for n,v in net_nodes.items() if len(v)<2 and not n.startswith("unconnected")]
print("сетей в нетлисте:",len(net_nodes),"| сетей с ОДНИМ узлом (подозрительно):",single)
for n in ("VBUS","VBAT","+3V3","GND","USB_DP","USB_DM","CHG_STAT","I2C_SCL"):
    print("  %-9s %2d узлов"%(n,len(net_nodes[n])))
sys.exit(1 if bad else 0)
