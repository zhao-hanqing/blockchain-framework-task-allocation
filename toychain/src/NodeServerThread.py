from toychain.src.Block import TaskNode, TaskTree
import dill as pickle
from toychain.src.wire import to_wire, from_wire
import threading

import socket
import struct
import time
import urllib.parse
from queue import Queue
from time import sleep

from toychain.src import constants
from toychain.src.MessageHandler import MessageHandler
from toychain.src.constants import ENCODING

import logging
logger = logging.getLogger('w3')

# Every message is prefixed with its length so the receiver knows when it has all of it
HEADER = struct.Struct('!Q')



class NodeServerThread(threading.Thread):
    """
    Thread answering to requests, every node has one
    """

    def __init__(self, node, host, port, id):
        super().__init__()

        self.sock = None
        self.id = id
        self.node = node
        self.host = host
        self.port = port
        self.max_packet = 0

        self.message_handler = MessageHandler(self)

        self.terminate_flag = threading.Event()

        print("Node " + str(self.id) + " starting on port " + str(self.port))

    def run(self):
        """
        Waiting for one other Node to connect
        """
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.host, self.port))

        while not self.terminate_flag.is_set():
            try:
                self.sock.settimeout(5)
                self.sock.listen(1)
                client_sock, client_address = self.sock.accept()

            except socket.timeout:
                continue

            # A failed exchange with one peer must not kill the server, otherwise no peer can sync from this node again
            try:
                self.handle_connection(client_sock)
            except Exception:
                logger.exception(f"Node {self.id} failed to answer {client_address}")
            finally:
                client_sock.close()

            sleep(0.00001)

        self.sock.shutdown(True)
        self.sock.close()
        print("Node " + str(self.id) + " stopped")

    def handle_connection(self, sock):
        """
        Answer with the asked information
        """

        # Receive request
        data = self.receive(sock)
        request = from_wire(pickle.loads(data))
        #request = pickle.loads(data)
        #print("this req data: ", request)

        # Send the answer
        answer = self.message_handler.handle_request(request)
        #print("this req answer: ", answer)
        safe = to_wire(answer)
        self.send(pickle.dumps(safe), sock)
        #self.send(pickle.dumps(answer), sock)

    def send_request(self, enode, request):
        """
        Sends a request and returns the answer
        """
        parsed_enode = urllib.parse.urlparse(enode)
        address = (parsed_enode.hostname, parsed_enode.port)
        
        # Send the request
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            sock.connect(address)
            #self.send(pickle.dumps(request), sock)
            self.send(pickle.dumps(to_wire(request)), sock)
        except Exception as e:
            print(f"Error Connecting to Address : {address}")
            sock.close()
            raise e
            
        # Get the answer
        try:
            data = self.receive(sock)
        finally:
            sock.close()
        try:
            answer = from_wire(pickle.loads(data))  # decode after receive
            #answer = pickle.loads(data)
        except EOFError as e:
            print(data)
            raise e
        self.message_handler.handle_answer(answer)

    def stop(self):
        self.terminate_flag.set()

    def send(self, data, sock):
        sock.sendall(HEADER.pack(len(data)) + data)


    def receive(self, sock):
        """
        Reads one length-prefixed message. A single recv() may return only part of a large
        message (e.g. a partial chain), so keep reading until the announced length has arrived.
        """
        size = HEADER.unpack(self._recv_exact(sock, HEADER.size))[0]
        if size > self.max_packet:
            # print('New max packet:', size)
            self.max_packet = size
        return self._recv_exact(sock, size)

    def _recv_exact(self, sock, size):
        data = []
        remaining = size
        while remaining > 0:
            packet = sock.recv(min(remaining, 65536))
            if not packet:
                raise ConnectionError(f"Connection closed with {remaining} of {size} bytes missing")
            data.append(packet)
            remaining -= len(packet)
        return b"".join(data)
