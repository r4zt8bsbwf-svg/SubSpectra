import socket
import threading
import json

HOST = "0.0.0.0"
PORT = 5000

def handle_client(conn, addr):
    print(f"Topside connected: {addr}")
    try:
        while True:
            data = conn.recv(4096)
            if not data:
                break

            message = json.loads(data.decode())
            print("Received packet:", message)

            response = {"status": "ok"}
            conn.sendall(json.dumps(response).encode())

    except Exception as e:
        print("Error:", e)

    finally:
        print("Disconnected:", addr)
        conn.close()

def start_server():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind((HOST, PORT))
        s.listen()
        print("SubSpectra backend listening...")
        while True:
            conn, addr = s.accept()
            threading.Thread(target=handle_client, args=(conn, addr)).start()
