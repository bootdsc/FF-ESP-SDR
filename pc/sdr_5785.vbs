Rem Opens FPV View already running SDR (USB) at 5785 MHz. Zero flash.
Set sh = CreateObject("WScript.Shell")
sh.CurrentDirectory = CreateObject("Scripting.FileSystemObject").GetParentFolderName(WScript.ScriptFullName)
sh.Run "pythonw -B -m fpvview --open-sdr 5785", 0, False
