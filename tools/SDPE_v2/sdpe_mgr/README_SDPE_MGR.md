# SDPE Built-in Manager Demo

This directory contains the demo project's `sdpe_requirement.json` and
the launcher templates distributed to GMP projects. The launchers read
the library locations in [sdpe_settings.json](../sdpe_settings.json).

Open a GMP command prompt with `GMP_PRO_LOCATION` set to the repository
root. Use `sdpe_edit.bat` to edit the project requirements. Validate and
regenerate the demo from this directory after saving changes.

```bat
sdpe_validate.bat
sdpe_generate.bat
```

The demo generates `ctrl_settings.h` and `ctrl_settings_matlab_init.m`
beside the requirements file. Keep these outputs local to the checkout.
The header includes `<ctl/hardware_preset/current_sensor/tmcs1133_b2a.h>`
from the global hardware library. To regenerate the library, run
`%GMP_PRO_LOCATION%\ctl\hardware_preset\gmp_sdpe_generate_all.bat`.

To deploy a manager for a suite, set `PROJECT_DIR` to the target
project directory and run the deployment tool.

```bat
"%GMP_PRO_LOCATION%\tools\SDPE_v2\gmp_sdpe_deploy_project_mgr.bat" "%PROJECT_DIR%"
```
