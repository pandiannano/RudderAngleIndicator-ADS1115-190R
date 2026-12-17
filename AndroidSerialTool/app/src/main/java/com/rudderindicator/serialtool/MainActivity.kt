package com.rudderindicator.serialtool

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.view.View
import android.widget.ArrayAdapter
import android.widget.ListView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import com.hoho.android.usbserial.driver.CdcAcmSerialDriver
import com.hoho.android.usbserial.driver.UsbSerialDriver
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import com.hoho.android.usbserial.util.SerialInputOutputManager
import com.rudderindicator.serialtool.databinding.ActivityMainBinding
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/** One entry in a configuration list: a human-readable label and the exact
 *  raw text the ESP32 firmware's serial console expects. */
data class CmdItem(val label: String, val command: String)

/** Decides whether an incoming log line is the firmware's confirmation for
 *  a given sent command, and whether it reports success. Mirrors
 *  matchResponse() in the Go/HTML versions of this tool, matched against
 *  the exact DBG(...) lines in RudderAngleIndicator.ino. */
object ResponseMatcher {
    fun match(cmd: String, line: String): Pair<Boolean, Boolean> = when {
        cmd == "MIN" -> Pair(line.startsWith("[CAL] MIN set"), true)
        cmd == "CENTER" -> Pair(line.startsWith("[CAL] CENTER set"), true)
        cmd == "MAX" -> Pair(line.startsWith("[CAL] MAX set"), true)
        cmd == "SAVE" ->
            if (line.startsWith("[CAL] save")) Pair(true, line.contains("OK")) else Pair(false, false)
        cmd == "RESET" ->
            if (line.startsWith("[CAL] reset")) Pair(true, line.contains("OK")) else Pair(false, false)
        cmd == "LVLSAVE" ->
            if (line.startsWith("[LVL] save")) Pair(true, line.contains("OK")) else Pair(false, false)
        cmd == "LVLRESET" ->
            if (line.startsWith("[LVL] reset")) Pair(true, line.contains("OK")) else Pair(false, false)
        cmd.startsWith("LVL") -> Pair(line.startsWith("[LVL] slot"), true)
        cmd == "ADCCHK" ->
            if (line.startsWith("[ADCCHK]")) Pair(true, line.contains("OK")) else Pair(false, false)
        cmd == "STATUS" -> Pair(line.startsWith("[STATUS]"), true)
        else -> Pair(false, false)
    }
}

class MainActivity : AppCompatActivity(), SerialInputOutputManager.Listener {

    private lateinit var binding: ActivityMainBinding

    // List 1 - rudder angle calibration (MIN/CENTER/MAX/SAVE/RESET, as
    // accepted by pollDebugSerial() in RudderAngleIndicator.ino).
    private val angleCommands = listOf(
        CmdItem("Set MIN (rudder held at full port)", "MIN"),
        CmdItem("Set CENTER (rudder held amidships)", "CENTER"),
        CmdItem("Set MAX (rudder held at full starboard)", "MAX"),
        CmdItem("Save angle calibration to flash", "SAVE"),
        CmdItem("Reset angle calibration to factory defaults", "RESET"),
    )

    // List 2 - float/oil level sender calibration (LVL0..LVL12, LVLSAVE,
    // LVLRESET).
    private val levelCommands: List<CmdItem> = buildList {
        for (i in 0..12) add(CmdItem("Capture current level into slot $i", "LVL$i"))
        add(CmdItem("Save float-level calibration to flash", "LVLSAVE"))
        add(CmdItem("Reset float-level calibration to factory defaults", "LVLRESET"))
    }

    // List 3 - diagnostics.
    private val diagCommands = listOf(
        CmdItem("Print full status (angle, level, ADC self-check)", "STATUS"),
        CmdItem("Force ADC reference self-check now", "ADCCHK"),
    )

    private lateinit var tabCommands: List<List<CmdItem>>
    private lateinit var lists: List<ListView>
    private lateinit var selLabels: List<android.widget.TextView>
    private lateinit var resLabels: List<android.widget.TextView>

    private var usbSerialPort: UsbSerialPort? = null
    private var ioManager: SerialInputOutputManager? = null
    private var lineBuffer = StringBuilder()
    private var pendingCommand: String? = null
    private var pendingTab: Int = -1
    private val mainHandler = Handler(Looper.getMainLooper())
    private var logLines = 0

    /** usb-serial-for-android's default probe table only matches known USB-UART
     *  bridge chips (CP210x/CH34x/FTDI/...). An ESP32-C3's own native USB port
     *  (Espressif VID 0x303A) isn't in it, so it's added explicitly here for
     *  both PIDs Espressif ships (USB-Serial/JTAG peripheral and TinyUSB CDC). */
    private val usbProber: UsbSerialProber by lazy {
        val table = UsbSerialProber.getDefaultProbeTable()
        table.addProduct(0x303A, 0x1001, CdcAcmSerialDriver::class.java)
        table.addProduct(0x303A, 0x0002, CdcAcmSerialDriver::class.java)
        UsbSerialProber(table)
    }

    private val usbReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            if (ACTION_USB_PERMISSION != intent.action) return
            @Suppress("DEPRECATION")
            val device: UsbDevice? = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE)
            val granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
            if (granted && device != null) {
                openDeviceById(device)
            } else {
                appendLog("[USB permission denied]")
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        binding = ActivityMainBinding.inflate(layoutInflater)
        setContentView(binding.root)

        tabCommands = listOf(angleCommands, levelCommands, diagCommands)

        val filter = IntentFilter(ACTION_USB_PERMISSION)
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            registerReceiver(usbReceiver, filter, Context.RECEIVER_NOT_EXPORTED)
        } else {
            @Suppress("UnspecifiedRegisterReceiverFlag")
            registerReceiver(usbReceiver, filter)
        }

        lists = listOf(binding.list0, binding.list1, binding.list2)
        selLabels = listOf(binding.sel0, binding.sel1, binding.sel2)
        resLabels = listOf(binding.res0, binding.res1, binding.res2)

        for (t in 0..2) {
            lists[t].adapter = ArrayAdapter(
                this, android.R.layout.simple_list_item_single_choice,
                tabCommands[t].map { it.label },
            )
            lists[t].choiceMode = ListView.CHOICE_MODE_SINGLE
        }

        val baudValues = listOf("115200", "9600", "19200", "38400", "57600", "230400")
        binding.baudSpinner.adapter = ArrayAdapter(
            this, android.R.layout.simple_spinner_dropdown_item, baudValues,
        )

        binding.endingSpinner.adapter = ArrayAdapter(
            this, android.R.layout.simple_spinner_dropdown_item,
            listOf("LF (\\n)", "CRLF (\\r\\n)", "CR (\\r)", "None"),
        )

        binding.connectButton.setOnClickListener { onConnectClicked() }
        binding.sendButton.setOnClickListener { sendManual() }
        binding.clearLogButton.setOnClickListener {
            binding.logText.text = ""
            logLines = 0
        }

        val applyButtons = listOf(binding.apply0, binding.apply1, binding.apply2)
        for (t in 0..2) {
            applyButtons[t].setOnClickListener {
                val idx = lists[t].checkedItemPosition
                if (idx < 0) {
                    Toast.makeText(this, "Select an item in the list first.", Toast.LENGTH_SHORT).show()
                } else {
                    applyListCommand(t, tabCommands[t][idx])
                }
            }
        }

        setConnected(false)
    }

    override fun onDestroy() {
        super.onDestroy()
        try {
            unregisterReceiver(usbReceiver)
        } catch (_: IllegalArgumentException) {
            // already unregistered; harmless
        }
        closePort()
    }

    private fun setConnected(connected: Boolean) {
        if (connected) {
            binding.connStatusText.text = "Connected"
            binding.connectButton.text = "Disconnect"
            binding.baudSpinner.isEnabled = false
        } else {
            binding.connStatusText.text = "Disconnected"
            binding.connectButton.text = "Connect"
            binding.baudSpinner.isEnabled = true
        }
    }

    private fun onConnectClicked() {
        if (usbSerialPort != null) {
            closePort()
            setConnected(false)
            appendLog("[disconnected]")
            return
        }

        val usbManager = getSystemService(Context.USB_SERVICE) as UsbManager
        val drivers = usbProber.findAllDrivers(usbManager)
        if (drivers.isEmpty()) {
            Toast.makeText(
                this,
                "No USB serial device found. Plug in the ESP32 via a USB-OTG cable/adapter and try again.",
                Toast.LENGTH_LONG,
            ).show()
            return
        }
        val driver = drivers[0]
        val device = driver.device
        if (usbManager.hasPermission(device)) {
            openDeviceWithDriver(usbManager, driver)
        } else {
            val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                PendingIntent.FLAG_MUTABLE
            } else {
                0
            }
            val permissionIntent = PendingIntent.getBroadcast(
                this, 0, Intent(ACTION_USB_PERMISSION), flags,
            )
            usbManager.requestPermission(device, permissionIntent)
        }
    }

    private fun openDeviceById(device: UsbDevice) {
        val usbManager = getSystemService(Context.USB_SERVICE) as UsbManager
        val driver = usbProber.findAllDrivers(usbManager)
            .firstOrNull { it.device.deviceId == device.deviceId }
        if (driver == null) {
            appendLog("[USB device disappeared before it could be opened]")
            return
        }
        openDeviceWithDriver(usbManager, driver)
    }

    private fun openDeviceWithDriver(usbManager: UsbManager, driver: UsbSerialDriver) {
        val connection = usbManager.openDevice(driver.device)
        if (connection == null) {
            appendLog("[could not open USB device - check cable/permissions]")
            return
        }
        val port = driver.ports[0]
        val baudText = binding.baudSpinner.selectedItem as String
        try {
            port.open(connection)
            port.setParameters(baudText.toInt(), 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
        } catch (e: Exception) {
            appendLog("[open failed: ${e.message}]")
            try { port.close() } catch (_: Exception) {}
            return
        }
        usbSerialPort = port
        val mgr = SerialInputOutputManager(port, this)
        ioManager = mgr
        mgr.start()
        setConnected(true)
        appendLog("[connected @ $baudText baud]")
    }

    private fun closePort() {
        ioManager?.listener = null
        ioManager?.stop()
        ioManager = null
        try {
            usbSerialPort?.close()
        } catch (_: Exception) {
            // already closed / device unplugged
        }
        usbSerialPort = null
    }

    // SerialInputOutputManager.Listener - these two callbacks run on the
    // manager's own background thread, so every UI touch inside them is
    // dispatched to the main thread first.
    override fun onNewData(data: ByteArray) {
        mainHandler.post { handleIncomingBytes(data) }
    }

    override fun onRunError(e: Exception) {
        mainHandler.post {
            appendLog("[connection error: ${e.message}]")
            setConnected(false)
            usbSerialPort = null
        }
    }

    private fun handleIncomingBytes(data: ByteArray) {
        for (b in data) {
            val ch = (b.toInt() and 0xFF).toChar()
            if (ch == '\n') {
                var line = lineBuffer.toString()
                if (line.endsWith('\r')) line = line.dropLast(1)
                onIncomingLine(line)
                lineBuffer = StringBuilder()
            } else {
                lineBuffer.append(ch)
                if (lineBuffer.length > 4096) lineBuffer = StringBuilder() // runaway line safety valve
            }
        }
    }

    private fun onIncomingLine(line: String) {
        appendLog(line)
        val cmd = pendingCommand ?: return
        val (matched, ok) = ResponseMatcher.match(cmd, line)
        if (matched) {
            setResult(pendingTab, if (ok) "applied \u2014 $line" else "FAILED \u2014 $line")
            pendingCommand = null
        }
    }

    private fun appendLog(text: String) {
        val ts = SimpleDateFormat("HH:mm:ss", Locale.US).format(Date())
        binding.logText.append("$ts  $text\n")
        logLines++
        if (logLines > 4000) {
            val full = binding.logText.text.toString()
            val cut = full.indexOf('\n', 200000)
            if (cut in 0 until full.length) {
                binding.logText.text = full.substring(cut + 1)
                logLines -= 1000
            }
        }
        binding.logScroll.post { binding.logScroll.fullScroll(View.FOCUS_DOWN) }
    }

    private fun setSelected(tab: Int, label: String) {
        selLabels[tab].text = "Selected: $label"
    }

    private fun setResult(tab: Int, text: String) {
        resLabels[tab].text = "Result: $text"
    }

    private fun sendRaw(data: ByteArray, shown: String): Boolean {
        val port = usbSerialPort
        if (port == null) {
            appendLog(">> $shown   [SEND FAILED: not connected]")
            return false
        }
        return try {
            port.write(data, 1000)
            appendLog(">> $shown")
            true
        } catch (e: Exception) {
            appendLog(">> $shown   [SEND FAILED: ${e.message}]")
            false
        }
    }

    private fun applyListCommand(tab: Int, item: CmdItem) {
        if (usbSerialPort == null) {
            Toast.makeText(this, "Connect to the device first.", Toast.LENGTH_SHORT).show()
            return
        }
        setSelected(tab, item.label)
        if (!sendRaw((item.command + "\n").toByteArray(Charsets.US_ASCII), item.command)) {
            setResult(tab, "send failed")
            return
        }
        setResult(tab, "sent, waiting for response\u2026")
        pendingCommand = item.command
        pendingTab = tab
        mainHandler.postDelayed({
            if (pendingCommand == item.command && pendingTab == tab) {
                setResult(tab, "sent \u2014 no confirmation seen within 2.5s (it may still have applied; check the log)")
                pendingCommand = null
            }
        }, 2500)
    }

    private fun lineEndingBytes(choice: String): String = when (choice) {
        "None" -> ""
        "CR (\\r)" -> "\r"
        "CRLF (\\r\\n)" -> "\r\n"
        else -> "\n"
    }

    private fun sendManual() {
        if (usbSerialPort == null) {
            Toast.makeText(this, "Connect to the device first.", Toast.LENGTH_SHORT).show()
            return
        }
        val text = binding.manualCmdInput.text.toString()
        if (text.isEmpty()) return
        val ending = lineEndingBytes(binding.endingSpinner.selectedItem as String)
        sendRaw((text + ending).toByteArray(Charsets.US_ASCII), text)
        binding.manualCmdInput.setText("")
    }

    companion object {
        private const val ACTION_USB_PERMISSION = "com.rudderindicator.serialtool.USB_PERMISSION"
    }
}
