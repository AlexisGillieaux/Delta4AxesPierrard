using System.Diagnostics;
using System.Globalization;
using System.Text;

namespace PageUtilisateur;

internal sealed class FenetreRobot : Form
{
    [STAThread]
    private static void Main()
    {
        ApplicationConfiguration.Initialize();
        Application.Run(new FenetreRobot());
    }

    private readonly TextBox resultat = new()
    {
        Multiline = true,
        ReadOnly = true,
        ScrollBars = ScrollBars.Vertical,
        Dock = DockStyle.Fill,
        AccessibleName = "Résultat du calcul"
    };

    private readonly Label etat = new() { AutoSize = true, Text = "Prêt" };
    private readonly Button calculerAngles = new() { AutoSize = true, Text = "Calculer les angles" };
    private readonly Button calculerPose = new() { AutoSize = true, Text = "Calculer la pose" };

    private FenetreRobot()
    {
        Text = "Robot Delta · Page utilisateur";
        ClientSize = new Size(690, 415);
        MinimumSize = new Size(620, 420);
        StartPosition = FormStartPosition.CenterScreen;
        Font = new Font("Segoe UI", 10);

        var page = new TableLayoutPanel
        {
            ColumnCount = 1,
            RowCount = 6,
            Dock = DockStyle.Fill,
            Padding = new Padding(20)
        };
        page.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        page.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        page.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        page.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        page.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        page.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        Controls.Add(page);

        page.Controls.Add(new Label
        {
            Text = "Cinématique du robot Delta",
            Font = new Font(Font.FontFamily, 18, FontStyle.Bold),
            AutoSize = true
        }, 0, 0);
        page.Controls.Add(new Label
        {
            Text = "Calcul hors ligne · Pose de la bride dans le repère de la base",
            AutoSize = true,
            Margin = new Padding(3, 0, 3, 12)
        }, 0, 1);
        page.Controls.Add(CreerCalcul("Pose → angles", ["X (mm)", "Y (mm)", "Z (mm)", "Rz (°)"],
            ["0", "0", "-300", "0"], calculerAngles, "angles"), 0, 2);
        page.Controls.Add(CreerCalcul("Angles → pose", ["θ1 (°)", "θ2 (°)", "θ3 (°)", "θ4 (°)"],
            ["0", "0", "0", "0"], calculerPose, "pose"), 0, 3);
        page.Controls.Add(resultat, 0, 4);
        page.Controls.Add(etat, 0, 5);
    }

    private GroupBox CreerCalcul(string titre, string[] etiquettes, string[] valeurs,
        Button bouton, string calcul)
    {
        var groupe = new GroupBox { Text = titre, AutoSize = true, Dock = DockStyle.Top };
        var ligne = new FlowLayoutPanel
        {
            AutoSize = true,
            Dock = DockStyle.Top,
            WrapContents = false,
            Padding = new Padding(5)
        };
        var champs = new TextBox[etiquettes.Length];
        for (int i = 0; i < champs.Length; i++)
        {
            var colonne = new FlowLayoutPanel
            {
                AutoSize = true,
                FlowDirection = FlowDirection.TopDown,
                WrapContents = false
            };
            colonne.Controls.Add(new Label { Text = etiquettes[i], AutoSize = true });
            champs[i] = new TextBox { Text = valeurs[i], Width = 75, AccessibleName = etiquettes[i] };
            colonne.Controls.Add(champs[i]);
            ligne.Controls.Add(colonne);
        }
        bouton.Margin = new Padding(12, 20, 3, 3);
        bouton.Click += async (_, _) => await ExecuterCalcul(calcul, champs);
        ligne.Controls.Add(bouton);
        groupe.Controls.Add(ligne);
        return groupe;
    }

    private async Task ExecuterCalcul(string calcul, TextBox[] champs)
    {
        resultat.Clear();
        var valeurs = new double[champs.Length];
        for (int i = 0; i < champs.Length; i++)
        {
            string saisie = champs[i].Text.Trim().Replace(',', '.');
            if (!double.TryParse(saisie, NumberStyles.Float, CultureInfo.InvariantCulture, out valeurs[i])
                || !double.IsFinite(valeurs[i]))
            {
                etat.Text = $"Saisis un nombre valide pour {champs[i].AccessibleName}.";
                champs[i].Focus();
                return;
            }
        }

        calculerAngles.Enabled = calculerPose.Enabled = false;
        etat.Text = "Calcul en cours…";
        try
        {
            string script = TrouverScript();
            string? python = Environment.GetEnvironmentVariable("DELTA_PYTHON");
            var lancement = new ProcessStartInfo(python ?? "py")
            {
                UseShellExecute = false,
                CreateNoWindow = true,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8
            };
            if (python is null)
                lancement.ArgumentList.Add("-3");
            lancement.ArgumentList.Add("-X");
            lancement.ArgumentList.Add("utf8");
            lancement.ArgumentList.Add(script);
            lancement.ArgumentList.Add(calcul);
            lancement.ArgumentList.Add("--");
            foreach (double valeur in valeurs)
                lancement.ArgumentList.Add(valeur.ToString("R", CultureInfo.InvariantCulture));

            using var processus = Process.Start(lancement)!;
            Task<string> sortie = processus.StandardOutput.ReadToEndAsync();
            Task<string> erreur = processus.StandardError.ReadToEndAsync();
            await processus.WaitForExitAsync();
            resultat.Text = (processus.ExitCode == 0 ? await sortie : await erreur).Trim().ReplaceLineEndings();
            etat.Text = processus.ExitCode == 0 ? "Calcul terminé" : "Le calcul a échoué";
        }
        catch (System.ComponentModel.Win32Exception)
        {
            etat.Text = "Impossible de démarrer Python";
            resultat.Text = "Installe Python 3 avec le lanceur py, ou indique le chemin de python.exe dans DELTA_PYTHON.";
        }
        catch (IOException erreur)
        {
            etat.Text = "Le calcul a échoué";
            resultat.Text = erreur.Message;
        }
        finally
        {
            calculerAngles.Enabled = calculerPose.Enabled = true;
        }
    }

    private static string TrouverScript()
    {
        for (DirectoryInfo? dossier = new(AppContext.BaseDirectory); dossier is not null; dossier = dossier.Parent)
        {
            string chemin = Path.Combine(dossier.FullName, "calcul_robot.py");
            if (File.Exists(chemin))
                return chemin;
        }
        throw new FileNotFoundException("Le fichier calcul_robot.py est introuvable dans Page_Utilisateur.");
    }
}
