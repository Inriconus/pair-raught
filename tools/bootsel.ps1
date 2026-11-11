<#
    Ask a puck wearing the Pro Controller 2 identity for the UF2 bootloader.

    That identity has no serial console, so this is the way to reflash one
    without a physical double-tap: a HID output report carrying the signature
    switch2_usb.c watches for. Only the puck answers it; a real controller
    would take the same bytes as haptics and ignore them.

        powershell -ExecutionPolicy Bypass -File tools/bootsel.ps1

    The drive appears a second or so later.

    -Dongle instead reboots it into Steam dongle mode for one power-up, for
    a puck whose controller can no longer send the chord. -Pro1 reboots it
    as the Switch 1 Pro Controller, which has a serial console.
#>
param(
    [string]$VendorId  = "057E",
    [string]$ProductId = "2069",
    [switch]$List,
    [switch]$Pro1,
    [switch]$Dongle
)

Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;

public static class HidPoke
{
    [DllImport("hid.dll")] static extern void HidD_GetHidGuid(out Guid g);
    [DllImport("setupapi.dll", CharSet = CharSet.Unicode)]
    static extern IntPtr SetupDiGetClassDevs(ref Guid g, IntPtr e, IntPtr h, uint f);
    [DllImport("setupapi.dll")]
    static extern bool SetupDiEnumDeviceInterfaces(IntPtr s, IntPtr d, ref Guid g,
                                                   uint i, ref SP_DEVICE_INTERFACE_DATA a);
    [DllImport("setupapi.dll", CharSet = CharSet.Unicode)]
    static extern bool SetupDiGetDeviceInterfaceDetail(IntPtr s, ref SP_DEVICE_INTERFACE_DATA a,
                                                       IntPtr d, uint size, ref uint need, IntPtr o);
    [DllImport("setupapi.dll")] static extern bool SetupDiDestroyDeviceInfoList(IntPtr s);
    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    static extern SafeFileHandle CreateFile(string p, uint access, uint share, IntPtr sec,
                                            uint disp, uint flags, IntPtr t);
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool WriteFile(SafeFileHandle h, byte[] buf, uint len, out uint wrote, IntPtr o);

    [StructLayout(LayoutKind.Sequential)]
    struct SP_DEVICE_INTERFACE_DATA { public uint cbSize; public Guid g; public uint flags; public IntPtr r; }

    // Every HID interface path on the machine, lower cased.
    public static string[] Paths()
    {
        Guid hid; HidD_GetHidGuid(out hid);
        IntPtr set = SetupDiGetClassDevs(ref hid, IntPtr.Zero, IntPtr.Zero, 0x12); // present | interface
        var found = new System.Collections.Generic.List<string>();
        var data = new SP_DEVICE_INTERFACE_DATA();
        data.cbSize = (uint)Marshal.SizeOf(data);
        for (uint i = 0; SetupDiEnumDeviceInterfaces(set, IntPtr.Zero, ref hid, i, ref data); i++)
        {
            uint need = 0;
            SetupDiGetDeviceInterfaceDetail(set, ref data, IntPtr.Zero, 0, ref need, IntPtr.Zero);
            IntPtr buf = Marshal.AllocHGlobal((int)need);
            Marshal.WriteInt32(buf, IntPtr.Size == 8 ? 8 : 6); // cbSize, as the API wants it
            if (SetupDiGetDeviceInterfaceDetail(set, ref data, buf, need, ref need, IntPtr.Zero))
                found.Add(Marshal.PtrToStringUni(new IntPtr(buf.ToInt64() + 4)).ToLowerInvariant());
            Marshal.FreeHGlobal(buf);
        }
        SetupDiDestroyDeviceInfoList(set);
        return found.ToArray();
    }

    public static string Write(string path, byte[] report)
    {
        using (var h = CreateFile(path, 0x40000000u, 3, IntPtr.Zero, 3, 0, IntPtr.Zero))
        {
            if (h.IsInvalid) return "open failed, error " + Marshal.GetLastWin32Error();
            uint wrote;
            if (!WriteFile(h, report, (uint)report.Length, out wrote, IntPtr.Zero))
                return "write failed, error " + Marshal.GetLastWin32Error();
            return "wrote " + wrote + " bytes";
        }
    }
}
'@

$paths = [HidPoke]::Paths()
if ($List) {
    Write-Host "$($paths.Count) HID interfaces:"
    $paths | ForEach-Object { Write-Host "  $_" }
    exit 0
}

$want = ("vid_{0}&pid_{1}" -f $VendorId, $ProductId).ToLowerInvariant()
$path = $paths | Where-Object { $_ -like "*$want*" } | Select-Object -First 1
if (-not $path) {
    Write-Error "no HID interface for $want; is the puck in the Pro Controller 2 identity?"
    exit 1
}

# report 2, then the signature, padded to the 63 bytes the report declares
$report = New-Object byte[] 64
if ($Dongle) {
    # come back as the Steam dongle, to pair a controller again
    [byte[]]$magic = 0x02, 0x52, 0x47, 0x54, 0x44, 0x4E, 0x47, 0x4C   # 02 R G T D N G L
} elseif ($Pro1) {
    # come back as the Switch 1 Pro Controller, which has a serial console
    [byte[]]$magic = 0x02, 0x52, 0x47, 0x54, 0x50, 0x52, 0x4F, 0x31   # 02 R G T P R O 1
} else {
    [byte[]]$magic = 0x02, 0x52, 0x47, 0x54, 0x42, 0x4F, 0x4F, 0x54   # 02 R G T B O O T
}
[Array]::Copy($magic, $report, $magic.Length)

Write-Host "poking $path"
Write-Host ([HidPoke]::Write($path, $report))
