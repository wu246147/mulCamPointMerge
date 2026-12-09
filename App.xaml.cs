using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Windows;

namespace MulCamPointMerge
{
    /// <summary>
    /// 负责离线工具的 WPF 启动。先把 GB 的 x64 检测产物加入当前进程的程序集和原生库搜索范围，
    /// 再创建窗口，避免控件或检测算法提前加载依赖。每个进程使用同一套运行库。
    /// </summary>
    public partial class App : Application
    {
        /// <summary>验证运行库路径、安装程序集解析器并打开离线检测窗口。</summary>
        /// <param name="e">WPF 启动参数。可用第一个参数指定 GB 软件的 x64 运行目录。</param>
        /// <remarks>仅在 UI 线程启动时调用。修改当前进程的 PATH。启动失败时显示原因并结束进程。</remarks>
        protected override void OnStartup(StartupEventArgs e)
        {
            base.OnStartup(e);
            try
            {
                string runtime = InitializeRuntime(e.Args.FirstOrDefault());
                ShowWindow(runtime);
            }
            catch (Exception error)
            {
                MessageBox.Show(error.GetBaseException().Message, "启动失败", MessageBoxButton.OK, MessageBoxImage.Error);
                Shutdown(1);
            }
        }

        /// <summary>
        /// 定位一套完整的 GB 检测软件运行库，再注册托管程序集解析器和原生 DLL 搜索路径。
        /// 自动查找时由近到远检查程序目录及其上级目录，兼容项目直接放置和位于同名解决方案子目录的布局。
        /// </summary>
        /// <param name="requestedDirectory">显式指定的运行目录。相对路径以当前工作目录为基准。传入空值或空白时启用自动查找，其他情况仅检查指定目录。</param>
        /// <returns>首个通过启动文件检查的运行目录的绝对路径。</returns>
        /// <exception cref="DirectoryNotFoundException">候选目录均缺少启动所需的文件。</exception>
        /// <exception cref="ArgumentException">显式路径的格式无效。</exception>
        /// <exception cref="NotSupportedException">显式路径包含不受支持的冒号格式。</exception>
        /// <exception cref="PathTooLongException">显式路径超出系统支持的长度。</exception>
        /// <remarks>在应用启动时调用一次。成功后会修改进程的 PATH，并在进程存续期间使用选定目录解析程序集。</remarks>
        internal static string InitializeRuntime(string requestedDirectory)
        {
            var candidates = new System.Collections.Generic.List<string>();
            if (!string.IsNullOrWhiteSpace(requestedDirectory))
                candidates.Add(Path.GetFullPath(requestedDirectory));
            else
            {
                for (var parent = new DirectoryInfo(AppDomain.CurrentDomain.BaseDirectory); parent != null; parent = parent.Parent)
                {
                    string projectRoot = Path.Combine(parent.FullName, "3DLaserGlueInspection_WPF");
                    candidates.Add(Path.Combine(projectRoot, "bin", "x64", "Debug"));
                    candidates.Add(Path.Combine(projectRoot, "3DLaserGlueInspection_WPF", "bin", "x64", "Debug"));
                }
            }

            string[] required = { "3DLaserGlueInspection.exe", "OpenCvSharp.dll", "halcondotnet.dll", "HelixToolkit.Wpf.dll" };
            string directory = candidates.FirstOrDefault(path => required.All(file => File.Exists(Path.Combine(path, file))));
            if (directory == null)
                throw new DirectoryNotFoundException("找不到 GB 检测软件的 x64 运行库。可在启动参数中指定运行目录。");

            AppDomain.CurrentDomain.AssemblyResolve += (_, args) =>
            {
                string name = new AssemblyName(args.Name).Name;
                string file = Path.Combine(directory, name + (name == "3DLaserGlueInspection" ? ".exe" : ".dll"));
                return File.Exists(file) ? Assembly.LoadFrom(file) : null;
            };
            string[] native = { Path.Combine(directory, "dll"), Path.Combine(directory, "dll", "x64"), directory };
            Environment.SetEnvironmentVariable("PATH", string.Join(";", native) + ";" + Environment.GetEnvironmentVariable("PATH"));
            return directory;
        }

        /// <summary>在依赖搜索路径就绪后创建窗口，将运行目录用于界面预设路径。</summary>
        /// <param name="runtime">已完成初始化的 GB 运行目录。</param>
        [MethodImpl(MethodImplOptions.NoInlining)]
        private void ShowWindow(string runtime)
        {
            MainWindow = new MainWindow(runtime);
            MainWindow.Show();
        }
    }
}
