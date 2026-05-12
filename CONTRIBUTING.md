# Contributing to AET Emergency Reverse System

Thank you for your interest in contributing to the AET Emergency Reverse System! We welcome all contributions.

## How to Contribute

### Reporting Bugs

Before creating bug reports, please check existing issues. When creating a bug report, include:

- **Clear title and description**
- **Steps to reproduce** the behavior
- **Expected behavior** vs actual behavior
- **Environment details** (Platform: NVIDIA Orin-X / Horizon J5 / Qualcomm SA8775P, SDK version, hardware configuration, etc.)
- **Screenshots or logs** if applicable

**Example:**
```
**Describe the bug**
Radar target parsing fails when receiving multi-target frames.

**To Reproduce**
1. Connect Bosch MRR radar
2. Run perception test
3. Observe parsing error in logs

**Expected behavior**
Should parse up to 32 targets correctly.

**Logs**
[error] radar_driver: Invalid frame format
```

### Suggesting Enhancements

Enhancement suggestions should include:

- **Use case** - Why is this feature needed?
- **Proposed solution** - How should it work?
- **Alternatives considered** - Other approaches you've thought about

### Pull Requests

1. **Fork** the repository
2. **Create a branch** for your feature:
   ```bash
   git checkout -b feature/your-feature-name
   ```
3. **Make your changes** following our coding standards
4. **Test thoroughly** on hardware if possible
5. **Commit** with clear messages:
   ```bash
   git commit -m "feat: add camera driver support for OV5640"
   ```
6. **Push** to your fork:
   ```bash
   git push origin feature/your-feature-name
   ```
7. **Open a Pull Request** with detailed description

## Coding Standards

### C Code Style

- Use **snake_case** for function and variable names
- Use **UPPER_CASE** for macros and constants
- Use **PascalCase** for struct and enum names
- Indent with **4 spaces** (no tabs)
- Maximum line length: **100 characters**

### Function Documentation

```c
/**
 * Calculate safe distance based on current speed
 * 
 * @param ego_speed Current vehicle speed (km/h)
 * @param obstacle_speed Obstacle speed (km/h)
 * @return Safe distance in meters
 */
float calc_safe_distance(float ego_speed, float obstacle_speed);
```

### Error Handling

- Always check return values
- Use standard POSIX error codes or platform-specific codes (e.g., `DRIVE_STATUS_*` for NVIDIA, `HB_STATUS_*` for Horizon)
- Log errors with appropriate severity level (ERROR, WARNING, INFO, DEBUG)

```c
int ret = some_function();
if (ret != 0) {
    LOG_ERROR("Function failed: error_code=%d", ret);
    return ret;
}
```

### Memory Management

- Always free allocated memory
- Check for NULL after malloc
- Use static allocation when possible for embedded systems

### Testing

- Test on actual hardware when possible
- Include test cases for new features
- Verify no memory leaks
- Check performance impact

## Commit Message Format

We follow [Conventional Commits](https://www.conventionalcommits.org/):

- `feat:` - New feature
- `fix:` - Bug fix
- `docs:` - Documentation changes
- `style:` - Code style changes (formatting)
- `refactor:` - Code refactoring
- `perf:` - Performance improvements
- `test:` - Adding or updating tests
- `chore:` - Maintenance tasks

**Examples:**
```
feat: add ultrasonic sensor driver
fix: correct Kalman filter covariance update
docs: update README with hardware setup guide
perf: optimize trajectory calculation
```

## Development Workflow

### Setting Up Development Environment

```bash
# Clone your fork
git clone https://github.com/yourusername/aet-emergency-reverse.git
cd aet-emergency-reverse

# Add upstream remote
git remote add upstream https://github.com/original/aet-emergency-reverse.git

# Create feature branch
git checkout -b feature/my-feature

# Keep up to date with upstream
git fetch upstream
git rebase upstream/main
```

### Before Submitting PR

- [ ] Code follows project style guide
- [ ] All tests pass
- [ ] Documentation updated
- [ ] No compiler warnings
- [ ] Commit messages are clear
- [ ] Branch is rebased on latest main

## Code Review Process

1. **Automated checks** - CI will run basic validation
2. **Maintainer review** - At least one maintainer reviews
3. **Feedback** - You may be asked to make changes
4. **Approval** - Once approved, PR will be merged

## Questions?

- Open an issue with your question
- Tag it with `question` label
- We'll respond within 48 hours

---

Thank you for contributing to make AET better! 🚀
