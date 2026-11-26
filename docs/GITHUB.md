# Publishing this folder to GitHub

This delivery is a local repository folder, not a published GitHub repository. No account credentials are needed to use it locally.

1. Create an empty repository in your GitHub account, e.g. `two-drone-search-sim`.
2. Extract the delivery ZIP and open a terminal inside the folder containing `pyproject.toml`.
3. Run the commands below, substituting your actual repository URL:

```bash
git init
git add .
git commit -m "Add two-drone ArduPilot search simulation"
git branch -M main
git remote add origin https://github.com/YOUR_USERNAME/two-drone-search-sim.git
git push -u origin main
```

Authenticate using GitHub's supported browser/token/SSH mechanism; never put tokens in project files.

If downloading on Windows and then transferring scripts to Linux, `.gitattributes` preserves LF line endings. Executable bits are not guaranteed by ZIP extraction, so documented run commands use `bash scripts/...` or `python scripts/...`.

On the Jetson:

```bash
git clone https://github.com/YOUR_USERNAME/two-drone-search-sim.git
cd two-drone-search-sim
```

Then follow `README.md` and `docs/INSTALL_JETSON.md`. Do not copy the Windows virtual environment to Linux. Do not upload `.venv`, build outputs, generated assets, model weights or experiment logs accidentally; they are ignored by default.

Before publication, review third-party model and asset licenses. Original project code is MIT; ArduPilot and other dependencies retain their own licenses. Do not apply the project MIT license to downloaded dependencies.
