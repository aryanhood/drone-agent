output "ecr_skycrew_url" {
  description = "ECR repository URL for the SkyCrew FastAPI container image."
  value       = aws_ecr_repository.skycrew.repository_url
}

output "ecr_px4_url" {
  description = "ECR repository URL for the mirrored PX4 SITL image."
  value       = aws_ecr_repository.px4.repository_url
}

output "secret_name" {
  description = "Secrets Manager secret name where real JSON keys must be entered in AWS Console."
  value       = aws_secretsmanager_secret.app_secrets.name
}

output "secret_arn" {
  description = "Secrets Manager secret ARN."
  value       = aws_secretsmanager_secret.app_secrets.arn
}

output "https_api_url" {
  description = "Live HTTPS URL for SkyCrew API (API Gateway HTTP API -> VPC Link -> internal ALB -> ECS Fargate)."
  value       = aws_apigatewayv2_api.skycrew.api_endpoint
}

output "alb_dns_name" {
  description = "Internal ALB DNS name (only reachable inside VPC via API Gateway VPC Link)."
  value       = aws_lb.skycrew.dns_name
}

output "ecs_cluster_name" {
  description = "ECS cluster name."
  value       = aws_ecs_cluster.skycrew.name
}

output "ecs_service_name" {
  description = "ECS service name."
  value       = aws_ecs_service.skycrew.name
}

output "cloudwatch_log_group" {
  description = "CloudWatch log group capturing both skycrew and px4 containers."
  value       = aws_cloudwatch_log_group.skycrew.name
}
