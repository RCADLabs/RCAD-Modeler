; RCAD Modeler installer. Build with: ISCC installer\rcad-modeler.iss  (output: dist\)
#define AppName "RCAD Modeler"
#define AppVersion "0.2.0"
#define AppExe "RCAD Modeler.exe"

[Setup]
AppId={{BAD5A5B3-6725-4809-A7E5-8FFD120D8B9C}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisher=RCAD
DefaultDirName={autopf}\RCAD Modeler
DefaultGroupName=RCAD
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
ChangesAssociations=yes
OutputDir=..\dist
OutputBaseFilename=RCAD-Modeler-Setup-{#AppVersion}
SetupIconFile=..\assets\rcad.ico
UninstallDisplayIcon={app}\{#AppExe}
UninstallDisplayName={#AppName}
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern

[Tasks]
Name: "associate"; Description: "Open RCAD parts (.rcadm), assemblies (.rcada) and linked drawings (.rcadd) with RCAD Modeler"; GroupDescription: "File types:"
Name: "desktopicon"; Description: "Create a &desktop shortcut"; GroupDescription: "Shortcuts:"; Flags: unchecked

[Files]
Source: "..\{#AppExe}"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\README.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\docs\images\*.png"; DestDir: "{app}\docs\images"; Flags: ignoreversion
Source: "..\assets\icon-256.png"; DestDir: "{app}\assets"; Flags: ignoreversion
Source: "..\assets\LUCIDE-LICENSE.txt"; DestDir: "{app}\assets"; Flags: ignoreversion
Source: "..\samples\*"; DestDir: "{app}\samples"; Flags: ignoreversion recursesubdirs

[Icons]
Name: "{autoprograms}\{#AppName}"; Filename: "{app}\{#AppExe}"
Name: "{autodesktop}\{#AppName}"; Filename: "{app}\{#AppExe}"; Tasks: desktopicon

[Registry]
Root: HKCU; Subkey: "Software\Classes\.rcadm"; ValueType: string; ValueData: "RCAD.Modeler.Part"; Flags: uninsdeletevalue; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\.rcada"; ValueType: string; ValueData: "RCAD.Modeler.Assembly"; Flags: uninsdeletevalue; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Part"; ValueType: string; ValueData: "RCAD part"; Flags: uninsdeletekey; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Part\DefaultIcon"; ValueType: string; ValueData: "{app}\{#AppExe},0"; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Part\shell\open\command"; ValueType: string; ValueData: """{app}\{#AppExe}"" ""%1"""; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Assembly"; ValueType: string; ValueData: "RCAD assembly"; Flags: uninsdeletekey; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Assembly\DefaultIcon"; ValueType: string; ValueData: "{app}\{#AppExe},0"; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Assembly\shell\open\command"; ValueType: string; ValueData: """{app}\{#AppExe}"" ""%1"""; Tasks: associate

Root: HKCU; Subkey: "Software\Classes\.rcadd"; ValueType: string; ValueData: "RCAD.Modeler.Drawing"; Flags: uninsdeletevalue; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Drawing"; ValueType: string; ValueData: "RCAD linked drawing"; Flags: uninsdeletekey; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Drawing\DefaultIcon"; ValueType: string; ValueData: "{app}\{#AppExe},0"; Tasks: associate
Root: HKCU; Subkey: "Software\Classes\RCAD.Modeler.Drawing\shell\open\command"; ValueType: string; ValueData: """{app}\{#AppExe}"" ""%1"""; Tasks: associate

[Run]
Filename: "{app}\{#AppExe}"; Description: "Launch {#AppName}"; Flags: nowait postinstall skipifsilent
