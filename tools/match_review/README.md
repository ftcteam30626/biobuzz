# Match review

The robot (`MatchLogger`) writes three files per TeleOp to `/sdcard/FIRST/MatchLogs/` on the Control Hub:

- `<ALLIANCE>_<date_time>_samples.csv` - about 20 rows per second: position, sticks, target and actual RPM, distance.
- `<ALLIANCE>_<date_time>_shots.csv` - one row per shot.
- `<ALLIANCE>_<date_time>_settings.txt` - the shooter settings the match ran with.

On the laptop, all match data lives in `MatchLogger\Data` (next to `TeamCode`).

## Steps after a match

1. Before PLAY, put the robot on `MatchLogger.START_X_IN / START_Y_IN / START_HEADING_DEG` (back-left corner on field 0,0).
2. Run the match, then let the OpMode stop so the files are closed.
3. Copy the files to the laptop (needs `adb` on the PATH and the Control Hub connected). The easy way is one script that copies the files, removes them from the hub only once each is on the laptop with the same size, and builds the pages (it deletes from the hub, so try `--keep` first):

```powershell
.\match
```

   On Windows you can also double-click `match.cmd`. On a Mac or Linux, run `python3 match.py` from the project folder. Add `--keep` to leave the files on the hub.

   If you do it by hand instead: `adb pull /sdcard/FIRST/MatchLogs/. D:\FTC\Software\biobuzz\MatchLogger\Data` (the `/.` matters), then step 4.

4. Build the review pages (Python 3, no extra packages). With no argument it builds every match in `MatchLogger\Data`:

```powershell
cd D:\FTC\Software\biobuzz
py tools\match_review\match_review.py
```

   Or build one match: `py tools\match_review\match_review.py MatchLogger\Data\RED_20261207_114554_shots.csv`

5. Open the `..._review.html` file next to the CSV in a browser (needs internet for the charts).
6. Enter balls scored (0 to 4) by clicking the slots in the first chart. Entries are saved in that browser for that match and are not written back to the CSV. "Download scores CSV" saves a copy.

`py tools\match_review\match_review.py --demo` builds an example from fake data.

The distance table is read from `Outtake.java`, so it always matches the robot code.
