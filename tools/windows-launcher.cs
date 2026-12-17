using System;
using System.Diagnostics;
using System.IO;
using System.Windows.Forms;
class Launcher {
  [STAThread] static void Main() {
    string root=AppDomain.CurrentDomain.BaseDirectory;
    string python=Path.Combine(root,"runtime","python","pythonw.exe");
    string script=Path.Combine(root,"run_studio.py");
    if (!File.Exists(python) || !File.Exists(script)) { MessageBox.Show("TVC Studio 文件不完整，请重新安装。","TVC Studio"); return; }
    try {
      var info=new ProcessStartInfo(python,"-s \""+script+"\"");
      info.UseShellExecute=false; info.CreateNoWindow=true; info.WorkingDirectory=root;
      info.EnvironmentVariables["PYTHONNOUSERSITE"]="1";
      info.EnvironmentVariables.Remove("PYTHONHOME");info.EnvironmentVariables.Remove("PYTHONPATH");
      Process.Start(info);
    } catch (Exception e) { MessageBox.Show("无法启动 TVC Studio："+e.Message,"TVC Studio"); }
  }
}
