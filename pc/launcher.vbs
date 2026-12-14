Rem Zero-flash launcher. Point a desktop shortcut at this.
Set sh = CreateObject("WScript.Shell")
sh.CurrentDirectory = CreateObject("Scripting.FileSystemObject").GetParentFolderName(WScript.ScriptFullName)
sh.Run "pythonw -B -m fpvview", 0, False
