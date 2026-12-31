package com.niko.companion

import android.service.notification.NotificationListenerService
import android.service.notification.StatusBarNotification
import android.app.Notification
import android.telecom.TelecomManager
import android.content.pm.PackageManager

class NikoNotificationListener : NotificationListenerService() {
    override fun onNotificationPosted(sbn: StatusBarNotification) {
        val n = sbn.notification ?: return
        val extras = n.extras ?: return
        val title = (extras.getCharSequence(Notification.EXTRA_TITLE)?.toString() ?: "").trim()
        val body = (extras.getCharSequence(Notification.EXTRA_BIG_TEXT)?.toString()
            ?: extras.getCharSequence(Notification.EXTRA_TEXT)?.toString() ?: "").trim()
        if (title.isBlank() && body.isBlank()) return
        val pkg = sbn.packageName ?: return
        if (pkg == packageName) return
        val app = try { packageManager.getApplicationLabel(packageManager.getApplicationInfo(pkg, 0)).toString() } catch (_: Exception) { pkg.substringAfterLast('.') }
        val cleanTitle = clean(title.ifBlank { app }, 24)
        val cleanBody = clean(body, 64)
        val command = when {
            n.category == Notification.CATEGORY_CALL -> "CALL:$cleanTitle|$cleanBody"
            pkg.contains("whatsapp", true) -> "WA:$cleanTitle|$cleanBody"
            pkg.contains("messaging", true) || pkg.contains("sms", true) -> "SMS:$cleanTitle|$cleanBody"
            else -> "APP:$cleanTitle|$cleanBody"
        }
        BleLink.sendLine(command)
    }
    private fun clean(s: String, max: Int): String = s.replace('|', '/').replace('\n', ' ').replace('\r', ' ').filter { it.code in 32..126 }.take(max)
}
