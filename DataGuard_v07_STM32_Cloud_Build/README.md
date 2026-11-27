# DataGuard v0.7 — STM32F103C8 cloud compile smoke test

This checks the STM32duino toolchain and compiles a self-contained 32-byte CRC-32 record sketch. **It does not run firmware on hardware, validate DHT22 or SD card wiring, or prove recovery.**

## Run on GitHub

1. Sign in to GitHub and create an empty repository (for example `dataguard-stm32-build`). You may select **Private**.
2. Upload the contents of this ZIP at the **repository root** while preserving folders. The workflow must appear at `.github/workflows/stm32-build.yml` and the sketch at `DataGuard_STM32_BuildTest/DataGuard_STM32_BuildTest.ino`.
3. Commit the files. Open the repository's **Actions** tab. If prompted, enable Actions for your repository.
4. Click **DataGuard STM32F103C8 compile**, then **Run workflow** (or inspect the automatically triggered build after commit).
5. Check the **Compile for Generic STM32F103C8Tx** log for success and memory usage.
6. Download the **DataGuard-STM32F103C8-build** artifact from the completed run if you need the compiled output.

The compile runs on GitHub's Ubuntu runner, not on your Windows computer.

## Board target

STM32duino core version `3.1.0`, board family `GenF1`, part number `GENERIC_F103C8TX`.

## If it fails

Copy the exact **first failed step** and its error lines. Do not disable Windows security; local Windows compilation is not required for this workflow.
