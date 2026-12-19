import time
import queue
import socket
import threading

import args
import utils
import thread_health
import global_constants as gc
from robot_link import protocol
from function_calls.function_caller import FunctionCaller


class ConnectionHandler:
    def __init__(self, function_caller: FunctionCaller, connection, address, number: int = None, verbose: int = 0,
                 on_command=None):
        self.function_caller = function_caller
        # called for every command received (robot_head.note_command: the robot is in use)
        self.on_command = on_command
        self.connection = connection
        self.address = address
        self.number = number
        self.verbose = verbose
        # commands to send to this client (RDK X3 -> Jetson direction), drained by sender()
        self.outgoing = queue.Queue()
        self._close_lock = threading.Lock()

    def enqueue_command(self, name: str, args=None) -> None:
        """Queue a command to be sent to this client (RDK X3 -> Jetson direction)."""
        self.outgoing.put((name, args))

    def receiver(self):
        """Receive JSON commands from the client and dispatch them via the FunctionCaller. Whatever ends the loop
        closes the connection, so the sender stops too and EthernetServer drops this handler."""
        connection = self.connection
        try:
            while self.connection is not None:
                command = protocol.recv_command(connection)
                if command is None:
                    break  # the client closed the connection (or framed an empty message)
                if self.on_command is not None:
                    self.on_command()
                try:
                    self.function_caller.call_function(function_name=command['name'], kwargs=command['args'])
                except Exception as e:
                    utils.print_exception(exception=e, message='Error when executing received function')
        except OSError as e:
            # ConnectionResetError: the client closed with data it had not read, which makes its kernel send a
            # reset instead of a clean close. A one-shot client (connect, send, close) does it whenever the state
            # queued on connect (draft_mode.py) reached it first. A disconnect, not an error.
            if self.connection is not None and self.verbose >= 1:
                print(f'Ethernet client {self.address}: connection lost ({type(e).__name__}: {e})')
        except Exception as e:
            # mostly a malformed message (not UTF-8, not JSON, not a JSON object): the stream cannot be trusted past it
            utils.print_exception(exception=e, message=f'Ethernet client {self.address}: receiver error')
        finally:
            self.close()

    def sender(self):
        """Send queued commands to the client (RDK X3 -> Jetson direction)."""
        connection = self.connection
        try:
            while self.connection is not None:
                try:
                    name, command_args = self.outgoing.get(timeout=0.3)
                except queue.Empty:
                    continue
                protocol.send_command(connection, name, command_args)
        except OSError as e:
            # the client went away, or the receiver closed the connection while a command was being sent
            if self.connection is not None and self.verbose >= 1:
                print(f'Ethernet client {self.address}: send failed ({type(e).__name__}: {e})')
        except Exception as e:
            utils.print_exception(exception=e, message='Ethernet server sender error')
        finally:
            self.close()

    def start(self):
        # Start the receiver and sender threads (the channel is full-duplex on one socket)
        if self.verbose >= 2:
            print('Starting client handler...')
        suffix = f'_{self.number}' if self.number is not None else ''
        receiver_thread = threading.Thread(
            target=self.receiver, name=f'ethernet_server_receiver{suffix}', daemon=True)
        sender_thread = threading.Thread(
            target=self.sender, name=f'ethernet_server_sender{suffix}', daemon=True)
        receiver_thread.start()
        sender_thread.start()
        if self.verbose >= 1:
            print(f'Receiver thread started: "{receiver_thread.name}"')
            print(f'Sender thread started: "{sender_thread.name}"')

    def close(self) -> None:
        """Idempotent, and safe from both threads at once. shutdown() before close(): on Linux, close() alone does
        not wake the other thread out of a blocking recv()."""
        with self._close_lock:
            connection, self.connection = self.connection, None
        if connection is None:
            return
        try:
            connection.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass  # already reset by the peer
        try:
            connection.close()
        except OSError:
            pass
        if self.verbose >= 1:
            print(f'Ethernet client {self.address}: connection closed.')


class EthernetServer:
    def __init__(self, robot_head, robot_body, arm, light, **kwargs):
        """
        Initializes the Ethernet server with the specified host and port.
        :param host: The hostname or IP address of the server.
        :param port: The port number on which the server is listening.
        """
        self.robot_head = robot_head
        self.robot_body = robot_body
        self.arm = arm
        self.light = light
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'ethernet_server.yaml', **kwargs)
        self.host = parameters['host']
        self.port = parameters['port']
        self.retry_interval = parameters['retry_interval']
        self.socket = None
        self.active_connections = []
        self.connection_counter = 0
        # called with each new ConnectionHandler, before it starts: a state the Jetson must know from the moment it
        # connects is queued here (draft_mode.py: whether the robot is drafting)
        self.on_connect = []
        self.is_active = False
        self.verbose = parameters['verbose']
        self.function_caller = FunctionCaller(
            robot_head=robot_head,
            robot_body=robot_body,
            arm=arm,
            light=light,
            verbose=self.verbose,
        )

    def stop(self) -> None:
        """
        Stops the Ethernet server and closes all active connections.
        """
        self.is_active = False
        if self.verbose >= 2:
            print("Stopping the server...")
        for connection in self.active_connections:
            connection.close()
        self.active_connections = []
        if self.socket:
            self.socket.close()
            self.socket = None
        if self.verbose >= 1:
            print("Server stopped. All connections closed.")

    def send_command(self, name: str, args=None) -> None:
        """
        Send a command to the connected client(s) (RDK X3 -> Jetson direction). Prunes any
        connections that have since closed.
        """
        for handler in list(self.active_connections):
            if handler.connection is None:
                self.active_connections.remove(handler)
            else:
                handler.enqueue_command(name, args)

    def start(self):
        """
        Starts the Ethernet server, listening for incoming connections.
        Accepts new connections and starts a handler for each connection.
        """
        server_thread = threading.Thread(target=self.wait_connections, name='ethernet_server')
        server_thread.start()

    def listen(self) -> None:
        listening = False
        if self.verbose >= 2:
            print(f'Starting server on {self.host}:{self.port}')
        while not listening:
            try:
                self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                # prevent "Address already in use" error
                self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                self.socket.bind((self.host, self.port))
                self.socket.listen()
                if self.verbose >= 2:
                    print(f"\tServer listening on {self.host}:{self.port}")
                self.is_active = True
                listening = True
            except socket.error as e:
                utils.print_exception(exception=e, message='Error starting server')
                if self.verbose >= 1:
                    print(f'\tServer failed starting. Retrying in {self.retry_interval} seconds...')
                listening = False
            time.sleep(self.retry_interval)

    def wait_connections(self):
        thread_health.register()
        try:
            self._wait_connections()
        except Exception as e:
            if not self.is_active:
                # stop() closed the socket under accept(): an intentional stop, not a crash
                thread_health.mark_stopped(reason='server stopped')
            else:
                thread_health.report_exception(exception=e, message='Ethernet server error')

    def _wait_connections(self):
        self.listen()

        while self.is_active:
            connection, address = self.socket.accept()
            thread_health.beat()
            self.connection_counter += 1
            new_connection = ConnectionHandler(
                function_caller=self.function_caller,
                connection=connection,
                address=address,
                number=self.connection_counter,
                verbose=self.verbose,
                on_command=self.robot_head.note_command,
            )
            self.active_connections.append(new_connection)
            for callback in self.on_connect:
                try:
                    callback(new_connection)
                except Exception as e:
                    utils.print_exception(exception=e, message='Ethernet server: on_connect callback failed')
            new_connection.start()

        if self.socket:
            self.socket.close()
        thread_health.mark_stopped(reason='server stopped')
        if self.verbose >= 1:
            print("Connection closed.")
