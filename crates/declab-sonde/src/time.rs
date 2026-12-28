// made by CasualArclamp
//! GPS week and time of week to UTC.

/// GPS − UTC since 2017-01-01 (IERS Bulletin C), for sondes that do not
/// send it.
pub const LEAP_S: i64 = 18;

/// "YYYY-MM-DD HH:MM:SS" of a GPS week and second of week, `leap` seconds
/// taken off.
pub fn utc(week: u32, second: u32, leap: i64) -> String {
    // The GPS epoch, 1980-01-06, is day 3657 from 1970-01-01.
    let s = (3657 + i64::from(week) * 7) * 86_400 + i64::from(second) - leap;
    let (y, m, d) = civil(s.div_euclid(86_400));
    let t = s.rem_euclid(86_400);
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02}",
        t / 3600,
        t / 60 % 60,
        t % 60
    )
}

/// Year, month, day of a day count from 1970-01-01 (Howard Hinnant's
/// `civil_from_days`, public domain).
fn civil(days: i64) -> (i64, i64, i64) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_dates() {
        assert_eq!(utc(0, 0, 0), "1980-01-06 00:00:00");
        // Week 2048 began on 2019-04-07.
        assert_eq!(utc(2048, 0, 0), "2019-04-07 00:00:00");
        assert_eq!(utc(2048, 0, LEAP_S), "2019-04-06 23:59:42");
    }
}
