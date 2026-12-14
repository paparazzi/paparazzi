package org.paparazziuav.pprzlinkrouter;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.net.wifi.WifiConfiguration;
import android.net.wifi.WifiManager;
import android.util.Log;
import java.lang.reflect.Method;
import java.nio.charset.StandardCharsets;

/**
 * Name of the handheld's Wi-Fi hotspot, from adb (the receiver needs the DUMP permission, which only the shell
 * has): am broadcast -n org.paparazziuav.pprzlinkrouter/.HotspotNameReceiver [--es name NAME]
 * Without a name it only reports the current one. The password and security are kept. The result is
 * "result=1, data=NAME" when set (or read), "result=0, data=reason" when not. A running hotspot uses the new
 * name when it is switched on again.
 */
public class HotspotNameReceiver extends BroadcastReceiver {
  private static final String TAG = "pprzlink_router";

  @Override
  public void onReceive(Context context, Intent intent) {
    String name = intent.getStringExtra("name");
    try {
      WifiManager wm = (WifiManager) context.getApplicationContext().getSystemService(Context.WIFI_SERVICE);
      // hidden API on Android 7 (CHANGE_WIFI_STATE)
      Method get = WifiManager.class.getMethod("getWifiApConfiguration");
      WifiConfiguration cfg = (WifiConfiguration) get.invoke(wm);
      if (name == null) {
        setResult(1, cfg == null ? "" : cfg.SSID, null);
        return;
      }
      int len = name.getBytes(StandardCharsets.UTF_8).length;
      if (len < 1 || len > 32) {
        setResult(0, "the name must be 1 to 32 bytes", null);
        return;
      }
      if (cfg == null) {
        cfg = new WifiConfiguration();
        cfg.allowedKeyManagement.set(WifiConfiguration.KeyMgmt.NONE);
      }
      cfg.SSID = name;
      Method set = WifiManager.class.getMethod("setWifiApConfiguration", WifiConfiguration.class);
      Object ok = set.invoke(wm, cfg);
      boolean done = !(ok instanceof Boolean) || (Boolean) ok;
      Method on = WifiManager.class.getMethod("isWifiApEnabled");
      boolean running = (Boolean) on.invoke(wm);
      Log.i(TAG, "hotspot name " + (done ? "set to " : "not set to ") + name + (running ? " (hotspot on)" : ""));
      setResult(done ? 1 : 0, done ? name + (running ? " (switch the hotspot off and on)" : "") : "refused", null);
    } catch (Exception e) {
      Throwable c = e.getCause() != null ? e.getCause() : e;
      Log.w(TAG, "Could not access the hotspot configuration", c);
      setResult(0, c.toString(), null);
    }
  }
}
