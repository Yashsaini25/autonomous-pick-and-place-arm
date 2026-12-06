"""Copy the stock Gazebo world and append the passive pose observer."""

import argparse
import os
from pathlib import Path
from xml.etree import ElementTree as ET


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stock',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('library',type=Path,nargs='?')
    parser.add_argument('socket',type=Path,nargs='?')
    parser.add_argument('--robot',help='Top-level model with existing physics joint-state components')
    parser.add_argument('--joint',action='append',default=[],help='Named joint to observe (repeatable)')
    parser.add_argument('--topic-timing',action='store_true',help='Record in-server pose callback timing')
    parser.add_argument('--serial-postupdate',action='store_true',
                        help='Run Gazebo post-update callbacks serially for the scheduling comparison')
    parser.add_argument('--progression',type=Path,nargs=2,metavar=('LIBRARY','SOCKET'),
                        help='Add a read-only phase profiler before and after physics')
    args = parser.parse_args()
    if bool(args.library)!=bool(args.socket) or not (args.library or args.progression):
        parser.error('Provide a pose observer or a phase profiler')
    if (args.robot or args.topic_timing) and not args.library:
        parser.error('Joint and topic timing require the pose observer')
    for library,socket in ([args.progression] if args.progression else []) + (
            [(args.library,args.socket)] if args.library else []):
        if not library.is_file() or not socket.is_absolute() or len(os.fsencode(socket))>=108:
            parser.error('Provide the built library and a short absolute Unix socket path')
    if bool(args.robot) != bool(args.joint) or len(args.joint) != len(set(args.joint)):
        parser.error('Supply one robot and a unique joint list together')
    stock = args.stock.read_bytes()
    # The vendor file starts with a usage comment containing literal CLI flags.
    _, start, document = stock.partition(b'\n<sdf version=')
    root = ET.fromstring(start + document)
    if root.find("world[@name='empty']") is None or stock.count(b'</world>') != 1:
        parser.error('Expected the stock empty Gazebo world')
    plugins = []
    if args.library:
        plugin = ET.Element('plugin',name='WorkstationPoseObserver',
                            filename=str(args.library.resolve()))
        ET.SubElement(plugin,'socket').text = str(args.socket)
        if args.robot:
            ET.SubElement(plugin,'robot').text = args.robot
        for joint in args.joint:
            ET.SubElement(plugin,'joint').text = joint
        if args.topic_timing:
            ET.SubElement(plugin,'topic_timing').text = 'true'
        plugins.append(plugin)
    if args.progression:
        library,socket = args.progression
        for name in ('WorkstationStepStart','WorkstationPhysicsStart','WorkstationStepFinish'):
            plugin = ET.Element('plugin',name=name,filename=str(library.resolve()))
            if name=='WorkstationStepFinish':
                ET.SubElement(plugin,'socket').text = str(socket)
            plugins.append(plugin)
    additions = b''.join(ET.tostring(plugin,encoding='utf-8') + b'\n  ' for plugin in plugins)
    if args.serial_postupdate:
        additions += (b'<gz:policies><parallel_postupdates>false</parallel_postupdates>'
                      b'</gz:policies>\n  ')
    with args.output.open('xb') as stream:
        stream.write(stock.replace(b'</world>',additions + b'</world>'))
