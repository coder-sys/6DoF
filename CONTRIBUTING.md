# Contributing

1. Create a feature branch.
2. Keep hardware-specific calibration changes clearly documented.
3. Test serial commands and servo limits on real hardware before merging.
4. Avoid increasing serial processing in a way that can starve `updateSmooth()`.
