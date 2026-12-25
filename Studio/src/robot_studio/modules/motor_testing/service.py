"""Motor operations only; shared connection owns transport and handshake."""
from ...communication.protocol import (
    DeviceError, detect_command, parse_detection, apply_node_command, parse_applied,
    save_node_command, parse_saved, bus_scan_command, parse_bus_nodes, select_node_command, parse_selected,
)


class MotorService:
    def __init__(self, connection):
        self.connection = connection
        self.nodes = ()

    def detect(self):
        return self.connection.request(detect_command, parse_detection, 20)

    def scan(self):
        """Listen only: which motors are on the bus."""
        self.nodes = ()

        def parse(line, rid):
            self.nodes = parse_bus_nodes(line, rid)
            return self.nodes
        return self.connection.request(bus_scan_command, parse, 10)

    def select(self, wanted):
        """Address one scanned motor. Never guess when there are several."""
        found = [node for node, _ in self.nodes]
        if len(found) == 1:
            wanted = found[0]
        elif wanted not in found:
            raise DeviceError("CHOOSE_MOTOR")
        return self.connection.request(lambda rid: select_node_command(rid, wanted),
                                       lambda line, rid: parse_selected(line, rid, wanted), 5)

    def apply_node(self, expected, target):
        return self.connection.request(
            lambda rid: apply_node_command(rid, expected, target),
            lambda line, rid: parse_applied(line, rid, target), 15)

    def save_node(self, target):
        return self.connection.request(
            lambda rid: save_node_command(rid, target),
            lambda line, rid: parse_saved(line, rid, target), 15)
