import socket
import threading
from typing import Any, Callable, List, Optional


class MavlinkTcpHub:
    """
    Puente/Hub MAVLink sobre TCP (127.0.0.1:5765 por defecto).
    Permite que nuestra estación de tierra abra el puerto COM (p. ej. COM8)
    y reenvíe bidireccionalmente los paquetes MAVLink a uno o varios clientes
    como el Mission Planner oficial (conectado por TCP -> 127.0.0.1:5765).
    """

    def __init__(self, host: str = "127.0.0.1", port: int = 5765, log_cb: Optional[Callable[[str, str], None]] = None):
        self.host = host
        self.port = port
        self.log = log_cb or (lambda lvl, msg: None)
        self._server_sock: Optional[socket.socket] = None
        self._vehicle: Optional[Any] = None
        self._running = False
        self._accept_thread: Optional[threading.Thread] = None
        self._clients: List[socket.socket] = []
        self._clients_lock = threading.Lock()
        self._write_lock = threading.Lock()

    @property
    def active(self) -> bool:
        return self._running and self._server_sock is not None

    @property
    def client_count(self) -> int:
        with self._clients_lock:
            return len(self._clients)

    def start(self, vehicle: Any) -> bool:
        self.stop()
        self._vehicle = vehicle
        try:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((self.host, self.port))
            srv.listen(5)
            srv.settimeout(0.5)
            self._server_sock = srv
            self._running = True
            self._accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
            self._accept_thread.start()
            self.log("INFO", f"Hub MAVLink TCP activo en {self.host}:{self.port} (conecta Mission Planner por TCP)")
            return True
        except OSError as exc:
            self.log("WARN", f"No se pudo abrir Hub MAVLink TCP en {self.host}:{self.port}: {exc}")
            self._server_sock = None
            self._running = False
            return False

    def stop(self):
        self._running = False
        if self._server_sock is not None:
            try:
                self._server_sock.close()
            except Exception:
                pass
            self._server_sock = None

        with self._clients_lock:
            clients = list(self._clients)
            self._clients.clear()
        for c in clients:
            try:
                c.close()
            except Exception:
                pass

        if self._accept_thread and self._accept_thread.is_alive():
            self._accept_thread.join(timeout=1.5)
        self._accept_thread = None
        self._vehicle = None

    def _accept_loop(self):
        while self._running and self._server_sock is not None:
            try:
                client_sock, addr = self._server_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                client_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                client_sock.settimeout(0.5)
            except Exception:
                pass

            with self._clients_lock:
                self._clients.append(client_sock)
                count = len(self._clients)
            self.log("INFO", f"Hub MAVLink: cliente conectado desde {addr[0]}:{addr[1]} ({count} activo/s)")
            threading.Thread(target=self._client_rx_loop, args=(client_sock, addr), daemon=True).start()

    def _client_rx_loop(self, client_sock: socket.socket, addr):
        try:
            while self._running:
                try:
                    data = client_sock.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                veh = self._vehicle
                if veh is not None:
                    try:
                        with self._write_lock:
                            veh.write(data)
                    except Exception:
                        pass
        finally:
            self._remove_client(client_sock, addr)

    def _remove_client(self, client_sock: socket.socket, addr=None):
        removed = False
        with self._clients_lock:
            if client_sock in self._clients:
                self._clients.remove(client_sock)
                removed = True
            count = len(self._clients)
        try:
            client_sock.close()
        except Exception:
            pass
        if removed and addr is not None:
            self.log("INFO", f"Hub MAVLink: cliente {addr[0]}:{addr[1]} desconectado ({count} activo/s)")

    def broadcast_message(self, msg: Any):
        """Reenvía los bytes crudos de un mensaje MAVLink recibido del dron a todos los clientes TCP."""
        if not self._running:
            return
        with self._clients_lock:
            if not self._clients:
                return
            clients = list(self._clients)

        get_buf = getattr(msg, "get_msgbuf", None)
        if not callable(get_buf):
            return
        try:
            raw = bytes(get_buf())
        except Exception:
            return
        if not raw:
            return

        dead = []
        for c in clients:
            try:
                c.sendall(raw)
            except OSError:
                dead.append(c)
        for c in dead:
            self._remove_client(c)
