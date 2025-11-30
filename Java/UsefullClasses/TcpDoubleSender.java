package UsefullClasses;

import java.io.DataOutputStream;
import java.io.IOException;
import java.net.InetAddress;
import java.net.Socket;

public class TcpDoubleSender {

    private final InetAddress address;
    private final int port;
    private Socket socket;
    private DataOutputStream out;

    public TcpDoubleSender(String host, int port) throws IOException {
        this.address = InetAddress.getByName(host);
        this.port = port;
        connect();
    }

    private void connect() throws IOException {
        socket = new Socket(address, port);
        out = new DataOutputStream(socket.getOutputStream());
    }

    /**
     * Sends an array of doubles using a simple protocol:
     * 1) int N = number of doubles
     * 2) N doubles (8 bytes each, big-endian)
     */
    public synchronized void send(double[] data) {
        if (data == null || data.length == 0) {
            return;  // nothing to send
        }

        try {
            if (socket == null || socket.isClosed() || !socket.isConnected()) {
                connect(); // re-establish connection
            }

            // Send length of array
            out.writeInt(data.length);

            // Send each double
            for (double d : data) {
                out.writeDouble(d);
            }

            out.flush();

        } catch (IOException e) {
            // Print error and attempt reconnect ONCE
            e.printStackTrace();
            tryReconnect();
        }
    }

    private void tryReconnect() {
        close();
        try {
            connect();
        } catch (IOException ex) {
            System.err.println("TCP reconnect failed: " + ex.getMessage());
        }
    }

    public synchronized void close() {
        try {
            if (out != null) {
                out.close();
            }
        } catch (IOException ignored) {}

        try {
            if (socket != null && !socket.isClosed()) {
                socket.close();
            }
        } catch (IOException ignored) {}
    }
}
