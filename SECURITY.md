# Security policy

## Scope

This repository is a local research and development prototype. It includes an
authenticated local GCS for computer vision events and video, and MAVLink
backends for simulator integrations. It is not a production flight system.

## Reporting a vulnerability

Please contact the project owner privately using the contact channel listed in
`README.md` (currently a maintainer placeholder). Do not open a public issue
containing exploit details, credentials, or private logs.

Include:

- affected component and version;
- reproduction steps without real credentials;
- potential impact;
- suggested mitigation, if known.

## Practices in this repository

- CV GCS HTTP and WebSocket endpoints require a shared local token. The token
  is compared with `hmac.compare_digest`.
- Sample configurations contain only the safe placeholder
  `change-me-local-token`. No real token is committed.
- Set `SS_CV_API_TOKEN` in the environment to override the placeholder for a
  real local deployment. Do not put real tokens in YAML or HTML.
- The browser viewer contains no token. The local proxy holds the token on the
  server side.
- The CV protocol accepts only `event`, `health`, `register`, and `frame`
  messages. Flight commands are not accepted.
- Authentication is never disabled for convenience.
- Audit journals are append-only and hash-chained. Do not edit them to change
  reported results.
- Secrets, private keys, and `.env` files are excluded by `.gitignore`.
  `.env.example`, if added later, must contain placeholders only.

## Credential handling for contributors

- Never paste bearer tokens or API keys into logs, issues, or evidence files.
- Redact tokens in screenshots and terminal captures.
- Use environment variables for local secrets.
- Rotate any credential that was accidentally exposed.

## Known security boundaries

- The GCS is intended for a trusted local network; it is not hardened for
  internet exposure.
- MAVLink hardware arming remains disabled unless explicitly configured and
  operator-authorized.
- The CV publisher has no autopilot dependency and cannot issue flight commands.
