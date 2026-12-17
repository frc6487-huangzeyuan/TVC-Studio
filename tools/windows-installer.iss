#ifndef SourceDir
  #error SourceDir is required
#endif
#ifndef OutputDir
  #error OutputDir is required
#endif
[Setup]
AppId={{A8C0E491-98B1-4870-94D4-F453B67C6E80}
AppName=TVC Studio
AppVersion=0.1.2
DefaultDirName={localappdata}\Programs\TVC Studio
DefaultGroupName=TVC Studio
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
OutputDir={#OutputDir}
OutputBaseFilename=TVC-Studio-0.1.2-Setup
Compression=lzma2/fast
SolidCompression=yes
WizardStyle=modern
UninstallDisplayIcon={app}\TVC Studio.exe
[Files]
Source: "{#SourceDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs
[Icons]
Name: "{autoprograms}\TVC Studio"; Filename: "{app}\TVC Studio.exe"
Name: "{autodesktop}\TVC Studio"; Filename: "{app}\TVC Studio.exe"; Tasks: desktopicon
[Tasks]
Name: desktopicon; Description: "创建桌面快捷方式"; Flags: unchecked
[Run]
Filename: "{app}\TVC Studio.exe"; Description: "启动 TVC Studio"; Flags: nowait postinstall skipifsilent
