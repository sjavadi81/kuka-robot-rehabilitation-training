package UsefullClasses;


import java.io.IOException;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.nio.ByteBuffer;

public class UdpDoubleSender {

    private DatagramSocket socket;
    private InetAddress address;
    private int port;

    public UdpDoubleSender(String host, int port) {
        try {
            this.address = InetAddress.getByName(host);
            this.port = port;
            this.socket = new DatagramSocket();
        } catch (IOException e) {
            throw new RuntimeException("Failed to create UDP sender for " + host + ":" + port, e);
        }
    }

    public synchronized void send(double[] data) {
        if (socket == null || data == null || data.length == 0) {
            return;
        }

        try {
            ByteBuffer buffer = ByteBuffer.allocate(data.length * 8);
            for (double d : data) {
                buffer.putDouble(d);
            }

            byte[] payload = buffer.array();

            DatagramPacket packet =
                    new DatagramPacket(payload, payload.length, address, port);

            socket.send(packet);

        } catch (IOException e) {
            e.printStackTrace();  // replace with getLogger().error(...) if used in KUKA app
        }
    }

    public synchronized void close() {
        if (socket != null && !socket.isClosed()) {
            socket.close();
        }
    }
}
