package com.niko.companion

import android.Manifest
import android.app.Activity
import android.bluetooth.BluetoothAdapter
import android.content.Intent
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.provider.Settings
import android.widget.Button
import android.widget.LinearLayout
import android.widget.TextView
import android.view.Gravity

class MainActivity : Activity() {
    private lateinit var state: TextView
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val root = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(28, 40, 28, 24); gravity = Gravity.CENTER_HORIZONTAL }
        val heading = TextView(this).apply { text = "NIKO COMPANION"; textSize = 24f; gravity = Gravity.CENTER; setPadding(0, 12, 0, 24) }
        state = TextView(this).apply { text = "Disconnected"; textSize = 16f; gravity = Gravity.CENTER; setPadding(0, 18, 0, 24) }
        val scan = Button(this).apply { text = "CONNECT TO NIKO"; setOnClickListener { requestBleAndScan() } }
        val access = Button(this).apply { text = "ENABLE NOTIFICATION ACCESS"; setOnClickListener { startActivity(Intent(Settings.ACTION_NOTIFICATION_LISTENER_SETTINGS)) } }
        val note = TextView(this).apply { text = "V1 forwards notification text over BLE. Filtering and display remain on Niko. Keep this app running after connecting."; textSize = 13f; setPadding(0, 28, 0, 0) }
        root.addView(heading); root.addView(state); root.addView(scan); root.addView(access); root.addView(note)
        setContentView(root)
        BleLink.setListener { runOnUiThread { state.text = it } }
    }
    private fun requestBleAndScan() {
        if (Build.VERSION.SDK_INT >= 31) {
            requestPermissions(arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT), 10)
        } else {
            requestPermissions(arrayOf(Manifest.permission.ACCESS_FINE_LOCATION), 11)
        }
    }
    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == 10 && grantResults.isNotEmpty() && grantResults.all { it == android.content.pm.PackageManager.PERMISSION_GRANTED }) BleLink.scan(this)
        else if (requestCode == 11 && grantResults.isNotEmpty() && grantResults[0] == android.content.pm.PackageManager.PERMISSION_GRANTED) BleLink.scan(this)
        else state.text = "Bluetooth permissions required"
    }
}
