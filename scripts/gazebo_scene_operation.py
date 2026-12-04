"""Send one typed Gazebo scene transaction from a fresh transport process."""
import argparse
import sys

from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.entity_factory_pb2 import EntityFactory
from gz.msgs.entity_pb2 import Entity
from gz.transport import Node


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('create', 'remove'))
    operation = parser.parse_args().operation
    kind = EntityFactory if operation == 'create' else Entity
    request = kind.FromString(sys.stdin.buffer.read())
    ok, response = Node().request(f'/world/empty/{operation}', request, kind, Boolean, 5000)
    print('confirmed' if ok and response.data else 'unconfirmed')


if __name__ == '__main__':
    main()
