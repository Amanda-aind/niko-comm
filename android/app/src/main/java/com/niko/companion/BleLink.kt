package com.niko.companion

import android.bluetooth.*
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.content.Context
import android.os.ParcelUuid
import java.util.UUID

object BleLink {
    private val serviceId = UUID.fromString("7b7e0001-7a5d-4f3b-9d1a-6c8e2f4a1000")
    private val rxId = UUID.fromString("7b7e0002-7a5d-4f3b-9d1a-6c8e2f4a1000")
    var status: String = "Disconnected"
        private set
    private var gatt: BluetoothGatt? = null
    private var rx: BluetoothGattCharacteristic? = null
    private var listener: ((String) -> Unit)? = null
    fun setListener(cb: (String) -> Unit) { listener = cb; listener?.invoke(status) }
    private fun update(s: String) { status = s; listener?.invoke(s) }

    fun scan(context: Context) {
        val manager = context.getSystemService(BluetoothManager::class.java)
        val adapter = manager?.adapter ?: run { update("Bluetooth unavailable"); return }
        if (!adapter.isEnabled) { update("Turn Bluetooth on"); return }
        update("Scanning for Niko…")
        adapter.bluetoothLeScanner.startScan(object : ScanCallback() {
            override fun onScanResult(callbackType: Int, result: ScanResult) {
                val name = result.device.name ?: result.scanRecord?.deviceName
                if (name == "Niko" || result.scanRecord?.serviceUuids?.contains(ParcelUuid(serviceId)) == true) {
                    adapter.bluetoothLeScanner.stopScan(this)
                    update("Connecting to Niko…")
                    gatt?.close()
                    gatt = result.device.connectGatt(context.applicationContext, false, callback, BluetoothDevice.TRANSPORT_LE)
                }
            }
            override fun onScanFailed(errorCode: Int) { update("Scan failed: $errorCode") }
        })
    }

    private val callback = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, statusCode: Int, newState: Int) {
            if (newState == BluetoothProfile.STATE_CONNECTED) {
                update("Connected · discovering services")
                g.requestMtu(185)
                g.discoverServices()
            } else {
                rx = null; update("Disconnected")
            }
        }
        override fun onServicesDiscovered(g: BluetoothGatt, statusCode: Int) {
            rx = g.getService(serviceId)?.getCharacteristic(rxId)
            update(if (rx != null) "Connected to Niko" else "Connected, Niko service missing")
        }
        override fun onMtuChanged(g: BluetoothGatt, mtu: Int, statusCode: Int) { }
    }

    @Synchronized fun sendLine(line: String): Boolean {
        val g = gatt ?: return false
        val ch = rx ?: return false
        val bytes = (line.replace("\n", " ").replace("\r", " ") + "\n").toByteArray(Charsets.UTF_8)
        // BLE writes are split conservatively for compatibility with default MTU.
        var offset = 0
        while (offset < bytes.size) {
            val end = minOf(offset + 20, bytes.size)
            val chunk = bytes.copyOfRange(offset, end)
            ch.value = chunk
            ch.writeType = BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE
            if (!g.writeCharacteristic(ch)) return false
            offset = end
            try { Thread.sleep(12) } catch (_: InterruptedException) { }
        }
        return true
    }
}
