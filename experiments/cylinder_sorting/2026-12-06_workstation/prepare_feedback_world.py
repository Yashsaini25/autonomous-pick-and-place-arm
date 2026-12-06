"""Copy the stock Gazebo world and append the passive pose observer."""

import argparse
from pathlib import Path
from xml.etree import ElementTree as ET


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stock',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('library',type=Path)
    parser.add_argument('socket',type=Path)
    args = parser.parse_args()
    if not args.library.is_file() or not args.socket.is_absolute() or len(str(args.socket))>=108:
        parser.error('Provide the built observer and a short absolute Unix socket path')
    stock = args.stock.read_bytes()
    # The vendor file starts with a usage comment containing literal CLI flags.
    _, start, document = stock.partition(b'\n<sdf version=')
    root = ET.fromstring(start + document)
    if root.find("world[@name='empty']") is None or stock.count(b'</world>') != 1:
        parser.error('Expected the stock empty Gazebo world')
    plugin = ET.Element('plugin',name='WorkstationPoseObserver',
                        filename=str(args.library.resolve()))
    ET.SubElement(plugin,'socket').text = str(args.socket)
    with args.output.open('xb') as stream:
        stream.write(stock.replace(b'</world>',ET.tostring(plugin,encoding='utf-8') + b'\n  </world>'))
